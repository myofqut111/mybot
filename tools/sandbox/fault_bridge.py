#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""故障桥：把 <topic>_raw 转发到 <topic>，转发途中按 faults.json 里的开关注入故障。

    mock_robot --ros-args -r /scan:=/scan_raw      # 原始发布者改名到 _raw
    fault_bridge                                    # 这里注入后发回 /scan
    explore_node                                    # 照常订阅 /scan

这样开不开故障都不用重启，勾上就能看到效果。

faults/*.py 只需提供：
    LABEL = "丢帧"
    TOPIC = "/scan_raw"
    ARGS  = {"rate": 0.1}
    def inject(msg, args, ctx): ...   # 返回消息 或 None(丢弃)
ctx 提供 random() 与 delay(msg, seconds)。
"""
import importlib.util
import json
import os
import random
import time

try:
    import rclpy
    from rclpy.node import Node
    from std_msgs.msg import String
except ImportError:
    rclpy = None
    Node = object
    String = None

TYPE_TABLE = {
    "scan": ("sensor_msgs.msg", "LaserScan"),
    "odom": ("nav_msgs.msg", "Odometry"),
    "imu": ("sensor_msgs.msg", "Imu"),
    "image": ("sensor_msgs.msg", "Image"),
    "pose": ("geometry_msgs.msg", "PoseStamped"),
    "cmd_vel": ("geometry_msgs.msg", "Twist"),
}


def topic_key(topic):
    return topic.rstrip("/").rsplit("/", 1)[-1]


def type_key(key):
    """scan_raw -> scan：类型表按基础名登记。"""
    return key[:-4] if key.endswith("_raw") else key


def format_missing_raw_warning(topic):
    return "没有收到 %s：场景里要把发布者 remap 到 _raw 才有数据" % topic


def format_fault_stats(active, counts, ts=None):
    """格式化故障桥实时统计（纯函数，便于单测）。"""
    out_counts = {}
    for key, vals in (counts or {}).items():
        if len(vals) >= 3:
            out_counts[str(key)] = {
                "recv": int(vals[0]),
                "sent": int(vals[1]),
                "dropped": int(vals[2]),
                "delayed": int(vals[3]) if len(vals) >= 4 else 0,
            }
    return {
        "ts": round(float(time.time() if ts is None else ts), 3),
        "active": {str(k): dict(v or {}) for k, v in (active or {}).items()},
        "counts": out_counts,
    }


def load_fault_modules(directory):
    """扫目录，返回 {name: module}；坏文件跳过并留错误。"""
    modules, errors = {}, {}
    if not os.path.isdir(directory):
        return modules, errors
    for name in sorted(os.listdir(directory)):
        if not name.endswith(".py") or name.startswith("_"):
            continue
        path = os.path.join(directory, name)
        try:
            spec = importlib.util.spec_from_file_location("fault_" + name[:-3], path)
            module = importlib.util.module_from_spec(spec)
            spec.loader.exec_module(module)
            if not hasattr(module, "inject"):
                raise AttributeError("缺少 inject(msg, args, ctx)")
            modules[name[:-3]] = module
        except Exception as error:                    # noqa: BLE001
            errors[name[:-3]] = "%s: %s" % (type(error).__name__, error)
    return modules, errors


class Ctx:
    """给故障脚本的小工具：随机数 + 有界延迟队列。"""

    def __init__(self, max_pending=200):
        self.current_key = ""
        self.pending = []           # [(due_ts, topic_key, msg)]
        self._max_pending = max(1, int(max_pending))
        self.last_delayed = False
        self.overflow_dropped = 0

    def reset_call_flags(self):
        self.last_delayed = False
        self.overflow_dropped = 0

    def random(self):
        return random.random()

    def delay(self, msg, seconds):
        if seconds <= 0:
            return msg
        if len(self.pending) >= self._max_pending:
            idx = next((i for i, item in enumerate(self.pending) if item[1] == self.current_key), 0)
            self.pending.pop(idx)
            self.overflow_dropped += 1
        self.pending.append((time.time() + seconds, self.current_key, msg))
        self.last_delayed = True
        return None                 # 现在不发，到点了由桥统一发（计入 delayed，不计入 dropped）

    def due(self, now):
        ready, keep = [], []
        for item in self.pending:
            (ready if item[0] <= now else keep).append(item)
        self.pending = keep
        return ready

    def clear_key(self, key):
        if not self.pending:
            return
        self.pending = [item for item in self.pending if item[1] != key]


class FaultBridge(Node):
    def __init__(self):
        if rclpy is None:
            raise RuntimeError("未安装 rclpy，无法启动 FaultBridge 节点")
        super().__init__("fault_bridge")
        self.declare_parameter("root", os.path.expanduser("~/mybot_sim"))
        self.declare_parameter("guard_s", 3.0)
        root = self.get_parameter("root").value
        self._faults_dir = os.path.join(root, "faults")
        self._faults_file = os.path.join(root, "faults.json")
        self._guard_s = float(self.get_parameter("guard_s").value)

        self._modules, self._errors = load_fault_modules(self._faults_dir)
        self._dir_stamp = self._dir_snapshot()
        self._active = {}
        self._stamp = 0.0
        self._ctx = Ctx()
        self._pubs = {}             # topic_key -> publisher
        self._subs = {}             # topic_key -> subscription
        self._topics = {}           # topic_key -> input topic name (e.g. /scan_raw)
        self._last_rx = {}          # topic_key -> ts
        self._warned = set()
        self._err_warn_at = {}      # fault_name -> last warn ts
        self._counts = {}           # topic_key -> [recv, sent, dropped, delayed]
        self._stats_pub = self.create_publisher(String, "/sim/fault_stats", 10) if String is not None else None

        self._reload(force=True)
        self.create_timer(0.01, self._flush)
        self.create_timer(1.0, self._watch)
        self.create_timer(0.5, self._publish_stats)
        self.create_timer(self._guard_s, self._guard)
        for name, error in self._errors.items():
            self.get_logger().warn("故障脚本 %s 载入失败：%s" % (name, error))
        self.get_logger().info("故障桥就绪：%d 个脚本，当前启用 %s"
                               % (len(self._modules), sorted(self._active) or "无"))

    # ---------------------------------------------------------- 配置
    def _dir_snapshot(self):
        snap = {}
        if not os.path.isdir(self._faults_dir):
            return snap
        for name in sorted(os.listdir(self._faults_dir)):
            if not name.endswith(".py") or name.startswith("_"):
                continue
            path = os.path.join(self._faults_dir, name)
            try:
                snap[name] = os.path.getmtime(path)
            except OSError:
                pass
        return snap

    def _read_active(self):
        try:
            with open(self._faults_file, encoding="utf-8") as fh:
                data = json.load(fh)
            return {k: v for k, v in data.items() if k in self._modules}
        except Exception:                              # noqa: BLE001
            return {}

    def _reload(self, force=False):
        try:
            stamp = os.path.getmtime(self._faults_file)
        except OSError:
            stamp = 0.0
        if not force and stamp == self._stamp:
            return
        self._stamp = stamp
        prev = self._active
        active = self._read_active()
        if active != prev:
            disabled = set(prev) - set(active)
            for name in disabled:
                mod = self._modules.get(name)
                t = getattr(mod, "TOPIC", "") if mod else ""
                if t:
                    self._ctx.clear_key(topic_key(t))
            self._active = active
            self.get_logger().info("启用故障：%s" % (active or "无"))
        self._ensure_pipeline()

    def _topic_key(self, topic):
        return topic_key(topic)

    @staticmethod
    def _type_key(key):
        return type_key(key)

    def _ensure_pipeline(self):
        """为每个可能被注入的 topic 建好 _raw 订阅与正式话题发布器。"""
        wanted = set()
        for module in self._modules.values():
            if getattr(module, "TOPIC", ""):
                wanted.add(module.TOPIC)
        for name in self._active:
            mod = self._modules.get(name)
            topic = getattr(mod, "TOPIC", "") if mod else ""
            if topic:
                wanted.add(topic)
        for topic in wanted:
            key = self._topic_key(topic)
            if key in self._pubs:
                continue
            msg_cls = self._message_class(self._type_key(key))
            if msg_cls is None:
                self.get_logger().warn("不知道 %s 的消息类型，跳过" % topic)
                continue
            out = topic[:-4] if topic.endswith("_raw") else topic + "/out"
            # 用 RELIABLE（默认深度 10）：真车的 /scan /odom 都是可靠发布，
            # slip_node/EKF 按 RELIABLE 订阅；桥接若 BEST_EFFORT，它们会收不到。
            self._pubs[key] = self.create_publisher(msg_cls, out, 10)
            self._subs[key] = self.create_subscription(
                msg_cls, topic, lambda msg, k=key: self._on_raw(k, msg), 10)
            self._topics[key] = topic
            self._counts[key] = [0, 0, 0, 0]
            self.get_logger().info("管线：%s -> %s（%s）"
                                   % (topic, out, msg_cls.__name__))

    @staticmethod
    def _message_class(key):
        entry = TYPE_TABLE.get(key)
        if not entry:
            return None
        module_name, class_name = entry
        return getattr(importlib.import_module(module_name), class_name)

    # ---------------------------------------------------------- 数据面
    def _on_raw(self, key, msg):
        self._last_rx[key] = time.time()
        self._warned.discard(key)
        self._counts[key][0] += 1
        out = msg
        for name in list(self._active):
            module = self._modules.get(name)
            if module is None or self._topic_key(getattr(module, "TOPIC", "")) != key:
                continue
            args = dict(getattr(module, "ARGS", {}) or {})
            args.update(self._active.get(name) or {})
            self._ctx.current_key = key
            self._ctx.reset_call_flags()
            try:
                out = module.inject(out, args, self._ctx)
                self._err_warn_at.pop(name, None)
            except Exception as error:                 # noqa: BLE001
                now = time.time()
                if now - self._err_warn_at.get(name, 0.0) >= 5.0:
                    self._err_warn_at[name] = now
                    self.get_logger().warn("故障 %s 执行出错（本次直通）：%s" % (name, error))
                out = msg
            if self._ctx.overflow_dropped:
                self._counts[key][2] += self._ctx.overflow_dropped
            if out is None:
                if self._ctx.last_delayed:
                    self._counts[key][3] += 1
                else:
                    self._counts[key][2] += 1
                return
        self._publish(key, out)

    def _publish(self, key, msg):
        publisher = self._pubs.get(key)
        if publisher is None:
            return
        publisher.publish(msg)
        self._counts[key][1] += 1

    def _flush(self):
        if not self._ctx.pending:
            return
        for _, key, msg in self._ctx.due(time.time()):
            self._publish(key, msg)

    def _watch(self):
        snap = self._dir_snapshot()
        if snap != self._dir_stamp:
            self._dir_stamp = snap
            prev_errs = dict(self._errors)
            self._modules, self._errors = load_fault_modules(self._faults_dir)
            for name, error in self._errors.items():
                if prev_errs.get(name) != error:
                    self.get_logger().warn("故障脚本 %s 载入失败：%s" % (name, error))
            self.get_logger().info("已热重载故障脚本（%d 个可用）" % len(self._modules))
            self._reload(force=True)
            return
        self._reload()

    def _guard(self):
        now = time.time()
        for key in self._pubs:
            raw_topic = self._topics.get(key, "/" + key)
            if not raw_topic.endswith("_raw"):
                continue
            last = self._last_rx.get(key, 0.0)
            if now - last > 2 * self._guard_s and key not in self._warned:
                self._warned.add(key)
                self.get_logger().warn(format_missing_raw_warning(raw_topic))
        for key, vals in self._counts.items():
            recv, sent, dropped = vals[0], vals[1], vals[2]
            delayed = vals[3] if len(vals) >= 4 else 0
            self.get_logger().debug("%s 收 %d 发 %d 丢 %d 延 %d" % (key, recv, sent, dropped, delayed))

    def _publish_stats(self):
        if self._stats_pub is None or String is None:
            return
        msg = String()
        msg.data = json.dumps(
            format_fault_stats(self._active, self._counts),
            ensure_ascii=False,
        )
        self._stats_pub.publish(msg)


def main():
    if rclpy is None:
        raise SystemExit("未安装 rclpy，无法运行 fault_bridge")
    rclpy.init()
    node = FaultBridge()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
