#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""mybot_sim 沙盒核心。

设计约束（见《沙盒方案》）：
  * 窗口只是遥控器，所有东西都是普通文件
  * 场景 = scenarios/ 下的可执行脚本（.sh 或 .launch.py）
  * 参数 = config/ 下的 yaml，扫到什么就是什么，不写死列表
  * 故障 = faults/ 下的 .py，由 fault_bridge 统一转发
  * 每个子进程单独注入 domain / 端口，不靠全局 export

用法：
    python3 simcore.py init [--src PATH] [--fresh]
    python3 simcore.py run SCENARIO
    python3 simcore.py stop
    python3 simcore.py rviz
    python3 simcore.py cleanup
    python3 simcore.py build [PKG ...]
    python3 simcore.py sync-src [--src PATH]
    python3 simcore.py refresh-templates
    python3 simcore.py reset
    python3 simcore.py list
    python3 simcore.py status
"""
import argparse
import ast
import json
import math
import os
import shlex
import shutil
import signal
import socket
import subprocess
import sys
import time

HOME = os.path.expanduser("~")
_DEFAULT_ROOT = (
    os.environ.get("MYBOT_SIM_ROOT")
    or os.environ.get("MYBOT_SIM_HOME")
    or os.path.join(HOME, "mybot_sim")
)
ROOT = _DEFAULT_ROOT
SANDBOX_DIR = os.path.dirname(os.path.abspath(__file__))
SRC_DEFAULT = os.path.join(HOME, "fishbot_full_ws", "src")
WS = os.path.join(ROOT, "ws")
STATE = os.path.join(ROOT, "sim.json")

DIRS = ("scenarios", "faults", "config", "data", "logs")
SKIP_DIRS = {"__pycache__", "build", "install", "log", ".git"}

_WORKSPACE_SOURCE_SNIPPET = """if [ -f "/opt/ros/${ROS_DISTRO:-humble}/setup.bash" ]; then
  source "/opt/ros/${ROS_DISTRO:-humble}/setup.bash"
elif [ -f "/opt/ros/humble/setup.bash" ]; then
  source "/opt/ros/humble/setup.bash"
fi
if [ -f "$HOME/fishbot_full_ws/install/setup.bash" ]; then
  source "$HOME/fishbot_full_ws/install/setup.bash"
fi
if [ -f "$MYBOT_SIM_ROOT/ws/install/local_setup.bash" ]; then
  source "$MYBOT_SIM_ROOT/ws/install/local_setup.bash"
elif [ -f "$MYBOT_SIM_ROOT/ws/install/setup.bash" ]; then
  source "$MYBOT_SIM_ROOT/ws/install/setup.bash"
fi"""


def _ws_dir():
    if ROOT != _DEFAULT_ROOT and WS == os.path.join(_DEFAULT_ROOT, "ws"):
        return os.path.join(ROOT, "ws")
    return WS


def _state_path():
    if ROOT != _DEFAULT_ROOT and STATE == os.path.join(_DEFAULT_ROOT, "sim.json"):
        return os.path.join(ROOT, "sim.json")
    return STATE


# --------------------------------------------------------------- 基础工具
def ensure_dirs():
    for name in DIRS:
        os.makedirs(os.path.join(ROOT, name), exist_ok=True)
    os.makedirs(os.path.join(_ws_dir(), "src"), exist_ok=True)


def load_state():
    try:
        with open(_state_path(), encoding="utf-8") as fh:
            return json.load(fh)
    except Exception:
        return {}


def save_state(state):
    path = _state_path()
    os.makedirs(os.path.dirname(path), exist_ok=True)
    tmp = path + ".tmp"
    with open(tmp, "w", encoding="utf-8") as fh:
        json.dump(state, fh, ensure_ascii=False, indent=2)
    os.replace(tmp, path)


def port_free(port):
    with socket.socket() as sock:
        sock.settimeout(0.2)
        return sock.connect_ex(("127.0.0.1", port)) != 0


def alloc(state):
    """分配 domain 与端口：42 / 8180 起，被占就往后挪。"""
    used_domains = {int(v) for v in state.get("all_domains", [])}
    domain = int(state.get("domain", 42))
    while domain in used_domains and domain < 200:
        domain += 1
    port = int(state.get("http_port", 8180))
    while not port_free(port) and port < 9000:
        port += 1
    state["domain"] = domain
    state["http_port"] = port
    return state


def child_env(domain, port, extra=None):
    """每个子进程单独注入——不依赖父进程的全局 export。"""
    env = dict(os.environ)
    env["ROS_DOMAIN_ID"] = str(domain)
    env["MYBOT_SIM"] = "1"
    env["MYBOT_SIM_ROOT"] = ROOT
    env["MYBOT_SIM_HOME"] = ROOT
    env["MYBOT_SANDBOX_DIR"] = SANDBOX_DIR
    env["MYBOT_HTTP_PORT"] = str(port)
    env.pop("ROS_LOCALHOST_ONLY", None)
    if extra:
        env.update({k: str(v) for k, v in extra.items()})
    return env


def ros_env_prefix(domain):
    """构造非 login shell 下的 ROS 环境初始化片段，保证 ROS_DOMAIN_ID 不被 ~/.bashrc 覆盖。"""
    lines = _WORKSPACE_SOURCE_SNIPPET.splitlines()
    lines.append("export ROS_DOMAIN_ID=%s" % shlex.quote(str(domain)))
    return "\n".join(lines)


def build_rviz_command(domain):
    """构造在沙盒 domain 下启动 RViz（带 sandbox.rviz 配置）的命令。"""
    cfg = os.path.join(SANDBOX_DIR, "sandbox.rviz")
    rviz_cmd = "exec rviz2" + (" -d " + shlex.quote(cfg) if os.path.exists(cfg) else "")
    return ["bash", "-c", ros_env_prefix(domain) + "\n" + rviz_cmd]


# --------------------------------------------------------------- 目录扫描
def list_scenarios():
    out = []
    base = os.path.join(ROOT, "scenarios")
    if not os.path.isdir(base):
        return out
    for name in sorted(os.listdir(base)):
        if name.startswith(".") or not name.endswith((".sh", ".py")):
            continue
        path = os.path.join(base, name)
        out.append({"name": name, "path": path, "executable": os.access(path, os.X_OK)})
    return out


def _extract_fault_meta(source, path):
    """用 AST + literal_eval 提取模块级 LABEL / TOPIC / ARGS，不执行脚本代码。"""
    tree = ast.parse(source, filename=path)
    meta = {}
    has_inject = False
    for node in tree.body:
        if isinstance(node, ast.FunctionDef) and node.name == "inject":
            has_inject = True
            continue
        if isinstance(node, ast.Assign):
            targets = [t.id for t in node.targets if isinstance(t, ast.Name)]
            value_node = node.value
        elif isinstance(node, ast.AnnAssign) and isinstance(node.target, ast.Name):
            targets = [node.target.id]
            value_node = node.value
        else:
            continue
        if value_node is None:
            continue
        for name in targets:
            if name in ("LABEL", "TOPIC", "ARGS"):
                meta[name] = ast.literal_eval(value_node)
    if not has_inject:
        raise AttributeError("缺少 inject(msg, args, ctx)")
    return meta


def list_faults():
    out = []
    base = os.path.join(ROOT, "faults")
    if not os.path.isdir(base):
        return out
    for name in sorted(os.listdir(base)):
        if not name.endswith(".py") or name.startswith("_"):
            continue
        path = os.path.join(base, name)
        info = {"name": name[:-3], "path": path, "label": name[:-3],
                "topic": "", "args": {}, "error": ""}
        try:
            with open(path, encoding="utf-8") as fh:
                source = fh.read()
            meta = _extract_fault_meta(source, path)
            info["label"] = str(meta.get("LABEL", info["label"]))
            info["topic"] = str(meta.get("TOPIC", "") or "")
            raw_args = meta.get("ARGS") or {}
            if not isinstance(raw_args, dict):
                raise TypeError("ARGS 必须是字典")
            info["args"] = dict(raw_args)
        except Exception as error:               # noqa: BLE001
            info["error"] = "%s: %s" % (type(error).__name__, error)
        out.append(info)
    return out


def list_params():
    """扫 config/*.yaml，返回 [{file, key, path, value, kind}]。

    只处理标量；数组/嵌套结构不渲染（按方案 A），交给用户改文件。
    """
    import yaml
    out = []
    base = os.path.join(ROOT, "config")
    if not os.path.isdir(base):
        return out
    for name in sorted(os.listdir(base)):
        if not name.endswith((".yaml", ".yml")):
            continue
        path = os.path.join(base, name)
        try:
            with open(path, encoding="utf-8") as fh:
                data = yaml.safe_load(fh) or {}
        except Exception as error:               # noqa: BLE001
            out.append({"file": name, "key": "<读不出来>", "path": "",
                        "value": "%s: %s" % (type(error).__name__, error),
                        "kind": "error"})
            continue
        out.extend(_walk(name, data, []))
    return out


def _walk(filename, node, prefix):
    rows = []
    if isinstance(node, dict):
        for key, value in node.items():
            rows.extend(_walk(filename, value, prefix + [str(key)]))
    elif isinstance(node, list):
        rows.append({"file": filename, "key": ".".join(prefix[-1:]),
                     "path": ".".join(prefix), "value": "数组，需改 yaml",
                     "kind": "complex"})
    else:
        kind = "bool" if isinstance(node, bool) else (
            "number" if isinstance(node, (int, float)) else "text")
        rows.append({"file": filename, "key": ".".join(prefix[-1:]),
                     "path": ".".join(prefix), "value": node, "kind": kind})
    return rows


def set_param(filename, path, value):
    """按路径回写一个标量；原子写入前做 yaml.safe_load 校验。"""
    import yaml
    full = os.path.join(ROOT, "config", filename)
    with open(full, encoding="utf-8") as fh:
        data = yaml.safe_load(fh) or {}
    keys = path.split(".")
    node = data
    for key in keys[:-1]:
        node = node[key]
    old = node[keys[-1]]
    if isinstance(old, bool):
        if isinstance(value, bool):
            new = value
        else:
            text = str(value).strip().lower()
            if text in ("1", "true", "yes", "on"):
                new = True
            elif text in ("0", "false", "no", "off"):
                new = False
            else:
                raise ValueError("布尔值无效：%r" % (value,))
    elif isinstance(old, int) and not isinstance(old, bool):
        text = str(value).strip()
        try:
            new = int(text)
        except ValueError:
            fval = float(text)
            if not fval.is_integer():
                raise ValueError("需要整数，收到：%r" % (value,))
            new = int(fval)
    elif isinstance(old, float):
        new = float(str(value).strip())
        if not math.isfinite(new):
            raise ValueError("浮点数不能为 nan/inf：%r" % (value,))
    else:
        new = value
    node[keys[-1]] = new
    tmp = full + ".tmp"
    try:
        with open(tmp, "w", encoding="utf-8") as fh:
            yaml.safe_dump(data, fh, allow_unicode=True, sort_keys=False)
        with open(tmp, encoding="utf-8") as fh:
            parsed = yaml.safe_load(fh)
        if not isinstance(parsed, dict):
            raise ValueError("回写校验失败：根节点不是映射")
        os.replace(tmp, full)
    except Exception:
        if os.path.exists(tmp):
            try:
                os.remove(tmp)
            except OSError:
                pass
        raise
    return old, new


# --------------------------------------------------------------- 源码复制
def copy_src(src):
    target = os.path.join(_ws_dir(), "src")
    if not os.path.isdir(src):
        raise SystemExit("源码目录不存在：%s" % src)
    if os.path.isdir(target) and os.listdir(target):
        backup = os.path.join(ROOT, "backup",
                              time.strftime("%Y%m%d_%H%M%S") + ".tar.gz")
        os.makedirs(os.path.dirname(backup), exist_ok=True)
        subprocess.run(["tar", "-czf", backup, "-C", _ws_dir(), "src"], check=False)
        print("已备份原 ws/src -> %s" % backup)
        shutil.rmtree(target)
    os.makedirs(target, exist_ok=True)
    for name in os.listdir(src):
        if name in SKIP_DIRS:
            continue
        source = os.path.join(src, name)
        dest = os.path.join(target, name)
        if os.path.isdir(source):
            shutil.copytree(source, dest,
                            ignore=shutil.ignore_patterns(*SKIP_DIRS))
        else:
            shutil.copy2(source, dest)
    count = sum(len(files) for _, _, files in os.walk(target))
    print("源码已复制 -> %s（%d 个文件）" % (target, count))
    return count


TEMPLATES = {
    "scenarios/sim_explore.sh": """#!/usr/bin/env bash
# 场景：mock 探索（正常）
set +u
source /opt/ros/humble/setup.bash
if [ -f "$HOME/fishbot_full_ws/install/setup.bash" ]; then
  source "$HOME/fishbot_full_ws/install/setup.bash"
fi
if [ -f "$MYBOT_SIM_ROOT/ws/install/local_setup.bash" ]; then
  source "$MYBOT_SIM_ROOT/ws/install/local_setup.bash"
elif [ -f "$MYBOT_SIM_ROOT/ws/install/setup.bash" ]; then
  source "$MYBOT_SIM_ROOT/ws/install/setup.bash"
fi
BRIDGE="${MYBOT_SANDBOX_DIR:-$HOME/fishbot_full_ws/tools/sandbox}/fault_bridge.py"
MAP="${MYBOT_SIM_MAP:-$HOME/maps/mock_partial.yaml}"
rm -f "$MYBOT_SIM_ROOT/data/blocked.json"
PARAM_ARGS=()
MOCK_REMAPS=(-r /scan:=/scan_raw -r /odom:=/odom_raw -r /cmd_vel:=/cmd_vel/out)
if [ -f "$MYBOT_SIM_ROOT/config/explore.yaml" ]; then
  PARAM_ARGS+=(--params-file "$MYBOT_SIM_ROOT/config/explore.yaml")
fi
PARAM_ARGS+=(-p blocked_file:="$MYBOT_SIM_ROOT/data/blocked.json")
if [ -f "$MAP" ]; then
  PARAM_ARGS+=(-p map_yaml:="$MAP" -p publish_map_topic:=/map)
  MOCK_REMAPS+=(-r /map:=/mock/map)
else
  echo "[sandbox] 未找到静态图 $MAP，将使用 /map 话题" >&2
fi
ros2 run fishbot_console mock_robot --ros-args "${MOCK_REMAPS[@]}" &
python3 "$BRIDGE" --ros-args -p root:="$MYBOT_SIM_ROOT" &
ros2 launch fishbot_bringup urdf2tf.launch.py &
sleep 2
exec ros2 run fishbot_explore explore_node --ros-args \\
  -r __node:=explore_node \\
  "${PARAM_ARGS[@]}" \\
  -p drive:=true -p autostart:=true -p look_around:=false \\
  -p max_duration_s:=600.0 -p save_map_dir:="$MYBOT_SIM_ROOT/data"
""",
    "scenarios/sim_explore_slip.sh": """#!/usr/bin/env bash
# 场景：探索 + 打滑底盘（10~35 s 轮子多走 80%，验证探索打滑恢复）
set +u
source /opt/ros/humble/setup.bash
if [ -f "$HOME/fishbot_full_ws/install/setup.bash" ]; then
  source "$HOME/fishbot_full_ws/install/setup.bash"
fi
if [ -f "$MYBOT_SIM_ROOT/ws/install/local_setup.bash" ]; then
  source "$MYBOT_SIM_ROOT/ws/install/local_setup.bash"
elif [ -f "$MYBOT_SIM_ROOT/ws/install/setup.bash" ]; then
  source "$MYBOT_SIM_ROOT/ws/install/setup.bash"
fi
BRIDGE="${MYBOT_SANDBOX_DIR:-$HOME/fishbot_full_ws/tools/sandbox}/fault_bridge.py"
MAP="${MYBOT_SIM_MAP:-$HOME/maps/mock_partial.yaml}"
rm -f "$MYBOT_SIM_ROOT/data/blocked.json"
PARAM_ARGS=()
MOCK_REMAPS=(-r /scan:=/scan_raw -r /odom:=/odom_raw -r /cmd_vel:=/cmd_vel/out)
if [ -f "$MYBOT_SIM_ROOT/config/explore.yaml" ]; then
  PARAM_ARGS+=(--params-file "$MYBOT_SIM_ROOT/config/explore.yaml")
fi
PARAM_ARGS+=(-p blocked_file:="$MYBOT_SIM_ROOT/data/blocked.json")
if [ -f "$MAP" ]; then
  PARAM_ARGS+=(-p map_yaml:="$MAP" -p publish_map_topic:=/map)
  MOCK_REMAPS+=(-r /map:=/mock/map)
else
  echo "[sandbox] 未找到静态图 $MAP，将使用 /map 话题" >&2
fi
ros2 run fishbot_console mock_robot --ros-args "${MOCK_REMAPS[@]}" \\
  -p slip_ratio:=0.8 -p slip_after_s:=10.0 -p slip_until_s:=35.0 &
python3 "$BRIDGE" --ros-args -p root:="$MYBOT_SIM_ROOT" &
ros2 launch fishbot_bringup urdf2tf.launch.py &
sleep 2
exec ros2 run fishbot_explore explore_node --ros-args \\
  -r __node:=explore_node \\
  "${PARAM_ARGS[@]}" \\
  -p drive:=true -p autostart:=true -p look_around:=false -p slip_enabled:=true \\
  -p max_duration_s:=600.0 -p slip_scan_change_ratio:=0.15 \\
  -p save_map_dir:="$MYBOT_SIM_ROOT/data"
""",
    "scenarios/sim_mapping.sh": """#!/usr/bin/env bash
# 场景：自主建图（slam + 探索 + 打滑保护，控制台/RViz 不开）
set +u
source /opt/ros/humble/setup.bash
if [ -f "$HOME/fishbot_full_ws/install/setup.bash" ]; then
  source "$HOME/fishbot_full_ws/install/setup.bash"
fi
if [ -f "$MYBOT_SIM_ROOT/ws/install/local_setup.bash" ]; then
  source "$MYBOT_SIM_ROOT/ws/install/local_setup.bash"
elif [ -f "$MYBOT_SIM_ROOT/ws/install/setup.bash" ]; then
  source "$MYBOT_SIM_ROOT/ws/install/setup.bash"
fi
BRIDGE="${MYBOT_SANDBOX_DIR:-$HOME/fishbot_full_ws/tools/sandbox}/fault_bridge.py"
EXTRA_ARGS=()
if [ -f "$MYBOT_SIM_ROOT/config/explore.yaml" ]; then
  EXTRA_ARGS+=(explore_params_file:="$MYBOT_SIM_ROOT/config/explore.yaml")
fi
ros2 run fishbot_console mock_robot --ros-args -r /scan:=/scan_raw -r /odom:=/odom_raw -r /cmd_vel:=/cmd_vel/out -r /map:=/mock/map \\
  -p publish_map_tf:=false -p publish_odom_tf:=false -p enable_fake_nav:=false \\
  -p publish_costmaps:=false -p publish_amcl:=false &
python3 "$BRIDGE" --ros-args -p root:="$MYBOT_SIM_ROOT" &
sleep 2
exec ros2 launch fishbot_mapping mapping.launch.py \\
  with_console:=false rviz:=false scan_match:=true with_slip:=true \\
  explore:=true autostart:=true "${EXTRA_ARGS[@]}"
""",
    "scenarios/sim_mapping_slip.sh": """#!/usr/bin/env bash
# 场景：自主建图 + 中途打滑（15~45 s 轮子比车多走 80%，之后恢复正常）
set +u
source /opt/ros/humble/setup.bash
if [ -f "$HOME/fishbot_full_ws/install/setup.bash" ]; then
  source "$HOME/fishbot_full_ws/install/setup.bash"
fi
if [ -f "$MYBOT_SIM_ROOT/ws/install/local_setup.bash" ]; then
  source "$MYBOT_SIM_ROOT/ws/install/local_setup.bash"
elif [ -f "$MYBOT_SIM_ROOT/ws/install/setup.bash" ]; then
  source "$MYBOT_SIM_ROOT/ws/install/setup.bash"
fi
BRIDGE="${MYBOT_SANDBOX_DIR:-$HOME/fishbot_full_ws/tools/sandbox}/fault_bridge.py"
EXTRA_ARGS=()
if [ -f "$MYBOT_SIM_ROOT/config/explore.yaml" ]; then
  EXTRA_ARGS+=(explore_params_file:="$MYBOT_SIM_ROOT/config/explore.yaml")
fi
ros2 run fishbot_console mock_robot --ros-args -r /scan:=/scan_raw -r /odom:=/odom_raw -r /cmd_vel:=/cmd_vel/out -r /map:=/mock/map \\
  -p publish_map_tf:=false -p publish_odom_tf:=false -p enable_fake_nav:=false \\
  -p publish_costmaps:=false -p publish_amcl:=false \\
  -p slip_ratio:=0.8 -p slip_after_s:=15.0 -p slip_until_s:=45.0 &
python3 "$BRIDGE" --ros-args -p root:="$MYBOT_SIM_ROOT" &
sleep 2
exec ros2 launch fishbot_mapping mapping.launch.py \\
  with_console:=false rviz:=false scan_match:=true with_slip:=true \\
  explore:=true autostart:=true "${EXTRA_ARGS[@]}"
""",
    "scenarios/sim_slip.sh": """#!/usr/bin/env bash
# 场景：只验打滑检测 + 恢复动作（8 s 后完全打滑：轮子转、车不动）
# 链路：mock -> fault_bridge -> slip_node 判 S1/S2 -> cmd_mux 让路 -> slip_executor 发后退
# 看 logs 里应出现：suspected -> confirmed -> 执行动作 back -> 解冻扣除 / 自检三数
set +u
source /opt/ros/humble/setup.bash
if [ -f "$HOME/fishbot_full_ws/install/setup.bash" ]; then
  source "$HOME/fishbot_full_ws/install/setup.bash"
fi
if [ -f "$MYBOT_SIM_ROOT/ws/install/local_setup.bash" ]; then
  source "$MYBOT_SIM_ROOT/ws/install/local_setup.bash"
elif [ -f "$MYBOT_SIM_ROOT/ws/install/setup.bash" ]; then
  source "$MYBOT_SIM_ROOT/ws/install/setup.bash"
fi
BRIDGE="${MYBOT_SANDBOX_DIR:-$HOME/fishbot_full_ws/tools/sandbox}/fault_bridge.py"
ros2 run fishbot_console mock_robot --ros-args -r /scan:=/scan_raw -r /odom:=/odom_raw -r /cmd_vel:=/cmd_vel/out \\
  -p slip_ratio:=1.0 -p slip_after_s:=8.0 &
python3 "$BRIDGE" --ros-args -p root:="$MYBOT_SIM_ROOT" &
ros2 launch fishbot_bringup urdf2tf.launch.py &
sleep 2
# 仲裁：导航指令走 /cmd_vel_nav，恢复动作走 /cmd_vel_slip，两路仲裁到 /cmd_vel
ros2 run fishbot_slip cmd_mux &
ros2 run fishbot_slip slip_executor &
sleep 1
# 没有指令轮子就不转，"打滑"也无从谈起——喂一条匀速前进（发到 nav 那一路）
ros2 topic pub -r 20 /cmd_vel_nav geometry_msgs/msg/Twist \\
  '{linear: {x: 0.15}, angular: {z: 0.0}}' >/dev/null 2>&1 &
exec ros2 run fishbot_slip slip_node --ros-args \\
  -p recovery_enabled:=true -p scan_topic:=/scan -p guard_warn_enabled:=false \\
  -p reset_service:='/slip/reset'
""",
    "faults/spike.py": '''"""尖刺：偶发把单个字段打到离谱值"""
LABEL = "尖刺"
TOPIC = "/scan_raw"
ARGS = {"rate": 0.02, "spike": 10.0}


def inject(msg, args, ctx):
    if ctx.random() >= float(args.get("rate", 0.0)):
        return msg
    value = float(args.get("spike", 10.0))
    if hasattr(msg, "ranges") and len(msg.ranges):
        idx = int(ctx.random() * len(msg.ranges)) % len(msg.ranges)
        msg.ranges[idx] = value
    elif hasattr(msg, "pose") and hasattr(msg.pose, "pose"):
        msg.pose.pose.position.x += value
    elif hasattr(msg, "twist") and hasattr(msg.twist, "twist"):
        msg.twist.twist.linear.x = value
    return msg
''',
    "faults/drop.py": '''"""丢帧：按概率丢掉消息，或整段切断 cut_s 秒"""
import time

LABEL = "丢帧"
TOPIC = "/scan_raw"
ARGS = {"rate": 0.1, "cut_s": 0.0}

_cut_until = 0.0
_cooldown_until = 0.0


def inject(msg, args, ctx):
    global _cut_until, _cooldown_until
    rate = float(args.get("rate", 0.0))
    cut_s = float(args.get("cut_s", 0.0))
    now = time.monotonic()
    if cut_s > 0.0:
        if now < _cut_until:
            return None
        if now >= _cooldown_until:
            # rate <= 0 表示周期性切断；rate > 0 表示按概率触发一段持续切断
            if rate <= 0.0 or ctx.random() < rate:
                _cut_until = now + cut_s
                _cooldown_until = _cut_until + max(cut_s, 1.0)
                return None
    if rate > 0.0 and ctx.random() < rate:
        return None
    return msg
''',
    "faults/noise.py": '''"""加噪：给 ranges / 位置类字段加高斯噪声"""
import math
import random

LABEL = "加噪"
TOPIC = "/scan_raw"
ARGS = {"sigma": 0.02}


def inject(msg, args, ctx):
    sigma = float(args.get("sigma", 0.0))
    if sigma <= 0.0:
        return msg
    if hasattr(msg, "ranges"):
        rmin = float(getattr(msg, "range_min", 0.0))
        rmax = float(getattr(msg, "range_max", 0.0))
        noisy = []
        for r in msg.ranges:
            if not math.isfinite(r):
                noisy.append(r)
                continue
            val = r + random.gauss(0.0, sigma)
            if rmax > rmin:
                val = min(rmax, max(rmin, val))
            else:
                val = max(0.0, val)
            noisy.append(val)
        msg.ranges = noisy
    elif hasattr(msg, "pose") and hasattr(msg, "pose") and hasattr(msg.pose, "pose"):
        pos = msg.pose.pose.position
        pos.x += random.gauss(0.0, sigma)
        pos.y += random.gauss(0.0, sigma)
    return msg
''',
    "faults/delay.py": '''"""延迟：攒够 delay_s 秒再放行"""
LABEL = "延迟"
TOPIC = "/scan_raw"
ARGS = {"delay_s": 3.0}


def inject(msg, args, ctx):
    return ctx.delay(msg, float(args.get("delay_s", 0.0)))
''',
    "faults/blind_sector.py": '''"""盲区：模拟雷达支架/污渍/玻璃遮挡一个角度扇区"""
import math

LABEL = "雷达盲区"
TOPIC = "/scan_raw"
ARGS = {"start_deg": -30.0, "width_deg": 60.0}


def inject(msg, args, ctx):
    if not hasattr(msg, "ranges") or not len(msg.ranges):
        return msg
    start = math.radians(float(args.get("start_deg", -30.0)))
    width = abs(math.radians(float(args.get("width_deg", 60.0))))
    a_min = float(getattr(msg, "angle_min", -math.pi))
    a_inc = float(getattr(msg, "angle_increment", 0.0))
    if a_inc <= 0.0:
        return msg
    out = list(msg.ranges)
    for i in range(len(out)):
        ang = a_min + i * a_inc
        diff = (ang - start + math.pi) % (2.0 * math.pi) - math.pi
        if 0.0 <= diff <= width or (diff < 0.0 and diff + 2.0 * math.pi <= width):
            out[i] = float("inf")
    msg.ranges = out
    return msg
''',
    "faults/ghost_obstacle.py": '''"""鬼影障碍：模拟反光/误检在车前造出一堵假墙"""
import math

LABEL = "鬼影障碍"
TOPIC = "/scan_raw"
ARGS = {"dist_m": 0.9, "center_deg": 0.0, "width_deg": 18.0}


def inject(msg, args, ctx):
    if not hasattr(msg, "ranges") or not len(msg.ranges):
        return msg
    dist = max(0.12, float(args.get("dist_m", 0.9)))
    center = math.radians(float(args.get("center_deg", 0.0)))
    half = abs(math.radians(float(args.get("width_deg", 18.0)))) * 0.5
    a_min = float(getattr(msg, "angle_min", -math.pi))
    a_inc = float(getattr(msg, "angle_increment", 0.0))
    if a_inc <= 0.0:
        return msg
    out = list(msg.ranges)
    for i in range(len(out)):
        ang = a_min + i * a_inc
        diff = abs((ang - center + math.pi) % (2.0 * math.pi) - math.pi)
        if diff <= half:
            cur = out[i]
            if not math.isfinite(cur) or cur > dist:
                out[i] = dist
    msg.ranges = out
    return msg
''',
    "faults/scan_stamp_drift.py": '''"""时钟偏移：模拟雷达与上位机时间不同步（触发 TF 外推失败/时间戳滞后）"""
LABEL = "雷达时钟偏"
TOPIC = "/scan_raw"
ARGS = {"offset_s": 1.2}


def inject(msg, args, ctx):
    offset = float(args.get("offset_s", 1.2))
    stamp = getattr(getattr(msg, "header", None), "stamp", None)
    if stamp is None or offset == 0.0:
        return msg
    total_ns = int(stamp.sec) * 1000000000 + int(stamp.nanosec) - int(offset * 1e9)
    if total_ns < 0:
        total_ns = 0
    stamp.sec = int(total_ns // 1000000000)
    stamp.nanosec = int(total_ns % 1000000000)
    return msg
''',
    "faults/odom_drift.py": '''"""里程计偏漂：模拟轮径标定偏差/单侧打滑导致 odom 位移放大与偏航漂移"""
import math

LABEL = "里程计偏漂"
TOPIC = "/odom_raw"
ARGS = {"scale": 1.35, "yaw_bias": 0.08}

_prev_x = None
_prev_y = None
_acc_dx = 0.0
_acc_dy = 0.0


def inject(msg, args, ctx):
    global _prev_x, _prev_y, _acc_dx, _acc_dy
    if not (hasattr(msg, "pose") and hasattr(msg.pose, "pose")):
        return msg
    scale = float(args.get("scale", 1.35))
    yaw_bias = float(args.get("yaw_bias", 0.08))
    pos = msg.pose.pose.position
    x, y = float(pos.x), float(pos.y)
    if _prev_x is None:
        _prev_x, _prev_y = x, y
        return msg
    dx = x - _prev_x
    dy = y - _prev_y
    _prev_x, _prev_y = x, y
    step = math.hypot(dx, dy)
    if step > 1e-6:
        c, s = math.cos(yaw_bias), math.sin(yaw_bias)
        rx = (dx * c - dy * s) * scale
        ry = (dx * s + dy * c) * scale
        _acc_dx += rx - dx
        _acc_dy += ry - dy
    pos.x = x + _acc_dx
    pos.y = y + _acc_dy
    if hasattr(msg, "twist") and hasattr(msg.twist, "twist"):
        msg.twist.twist.linear.x = float(msg.twist.twist.linear.x) * scale
    return msg
''',
    "faults/odom_freeze.py": '''"""编码器卡死：周期性定格 odom 位姿并把速度清零，模拟编码器掉线/MCU 卡顿"""
import time

LABEL = "编码器卡死"
TOPIC = "/odom_raw"
ARGS = {"freeze_s": 4.0, "period_s": 12.0}

_start = None
_frozen_pose = None


def inject(msg, args, ctx):
    global _start, _frozen_pose
    if not (hasattr(msg, "pose") and hasattr(msg.pose, "pose")):
        return msg
    freeze_s = max(0.5, float(args.get("freeze_s", 4.0)))
    period_s = max(freeze_s + 1.0, float(args.get("period_s", 12.0)))
    now = time.monotonic()
    if _start is None:
        _start = now
    phase = (now - _start) % period_s
    pos = msg.pose.pose.position
    ori = msg.pose.pose.orientation
    if phase < freeze_s:
        if _frozen_pose is None:
            _frozen_pose = (pos.x, pos.y, ori.z, ori.w)
        else:
            pos.x, pos.y, ori.z, ori.w = _frozen_pose
        if hasattr(msg, "twist") and hasattr(msg.twist, "twist"):
            msg.twist.twist.linear.x = 0.0
            msg.twist.twist.angular.z = 0.0
    else:
        _frozen_pose = None
    return msg
''',
    "faults/odom_drop.py": '''"""里程计丢帧：按概率丢弃或整段切断 /odom，模拟串口/CAN 通信抖动"""
import time

LABEL = "里程计丢帧"
TOPIC = "/odom_raw"
ARGS = {"rate": 0.4, "cut_s": 0.0}

_cut_until = 0.0
_cooldown_until = 0.0


def inject(msg, args, ctx):
    global _cut_until, _cooldown_until
    rate = float(args.get("rate", 0.4))
    cut_s = float(args.get("cut_s", 0.0))
    now = time.monotonic()
    if cut_s > 0.0:
        if now < _cut_until:
            return None
        if now >= _cooldown_until:
            if rate <= 0.0 or ctx.random() < rate:
                _cut_until = now + cut_s
                _cooldown_until = _cut_until + max(cut_s, 1.0)
                return None
    if rate > 0.0 and ctx.random() < rate:
        return None
    return msg
''',
    "faults/mcu_deadzone.py": '''"""MCU 死区/动力衰减：模拟欠压、电机阻力或 PWM 死区（低于死区速度归零）"""
LABEL = "MCU死区衰减"
TOPIC = "/cmd_vel"
ARGS = {"scale": 0.55, "deadzone": 0.08}


def inject(msg, args, ctx):
    if not (hasattr(msg, "linear") and hasattr(msg, "angular")):
        return msg
    scale = max(0.0, float(args.get("scale", 0.55)))
    dz = max(0.0, float(args.get("deadzone", 0.08)))
    vx = float(msg.linear.x)
    wz = float(msg.angular.z)
    msg.linear.x = 0.0 if abs(vx) < dz else vx * scale
    msg.angular.z = 0.0 if abs(wz) < dz else wz * scale
    return msg
''',
    "faults/mcu_steer_bias.py": '''"""MCU 跑偏/转向反相：模拟左右轮电机不对称偏航，或左右电机线接反（invert_w=true）"""
LABEL = "MCU跑偏反相"
TOPIC = "/cmd_vel"
ARGS = {"wz_bias": 0.25, "invert_w": False}


def inject(msg, args, ctx):
    if not (hasattr(msg, "linear") and hasattr(msg, "angular")):
        return msg
    bias = float(args.get("wz_bias", 0.25))
    invert_w = bool(args.get("invert_w", False))
    vx = float(msg.linear.x)
    wz = float(msg.angular.z)
    if invert_w:
        wz = -wz
    if abs(vx) > 0.01 or abs(wz) > 0.01:
        wz += bias
    msg.angular.z = wz
    return msg
''',
    "faults/mcu_cmd_timeout.py": '''"""MCU 急停/看门狗掉线：周期性把底盘速度指令清零，模拟串口断连或 ESP32 复位"""
import time

LABEL = "MCU看门狗停"
TOPIC = "/cmd_vel"
ARGS = {"cut_s": 3.5, "period_s": 12.0}

_start = None


def inject(msg, args, ctx):
    global _start
    if not (hasattr(msg, "linear") and hasattr(msg, "angular")):
        return msg
    cut_s = max(0.5, float(args.get("cut_s", 3.5)))
    period_s = max(cut_s + 1.0, float(args.get("period_s", 12.0)))
    now = time.monotonic()
    if _start is None:
        _start = now
    if ((now - _start) % period_s) < cut_s:
        msg.linear.x = 0.0
        msg.angular.z = 0.0
    return msg
''',
    "faults/link_cmd_delay.py": '''"""下行控制延迟：模拟 Wi-Fi/DDS 拥塞导致 /cmd_vel 滞后送达 MCU（易引起画龙/过冲）"""
LABEL = "控制链路延迟"
TOPIC = "/cmd_vel"
ARGS = {"delay_s": 0.8}


def inject(msg, args, ctx):
    return ctx.delay(msg, max(0.0, float(args.get("delay_s", 0.8))))
''',
    "faults/link_odom_delay.py": '''"""上行反馈抖动延迟：模拟串口/Wi-Fi 抖动导致 /odom 随机延迟（触发链路延迟告警与定位抖动）"""
LABEL = "反馈链路抖动"
TOPIC = "/odom_raw"
ARGS = {"delay_s": 0.6, "jitter_s": 0.3}


def inject(msg, args, ctx):
    base = max(0.0, float(args.get("delay_s", 0.6)))
    jitter = max(0.0, float(args.get("jitter_s", 0.3)))
    wait = max(0.0, base + (ctx.random() * 2.0 - 1.0) * jitter)
    return ctx.delay(msg, wait)
''',
}


SEED_CONFIGS = (
    ("fishbot_explore", "config/explore.yaml", "explore.yaml"),
    ("fishbot_patrol_v2", "config/patrol_v2.yaml", "patrol.yaml"),
    ("fishbot_console", "config/console.yaml", "console.yaml"),
)


def default_config_text(target, ws_install=None):
    """读取 SEED_CONFIGS 中对应配置文件的出厂默认内容（并规范化沙盒 blocked.json 路径）。"""
    base = ws_install or os.path.join(HOME, "fishbot_full_ws", "install")
    for package, rel, name in SEED_CONFIGS:
        if name != target:
            continue
        src = os.path.join(base, package, "share", package, rel)
        if not os.path.exists(src):
            return None
        with open(src, encoding="utf-8") as fh:
            text = fh.read()
        if target == "explore.yaml":
            blocked_dst = os.path.join(ROOT, "data", "blocked.json").replace("\\", "/")
            for legacy in ("~/.ros/mybot_blocked.json", "~/.ros/fishbot_blocked.json"):
                text = text.replace(legacy, blocked_dst)
        return text
    return None


def seed_configs(ws_install=None):
    """从已安装的 share 目录里挑几份 yaml 放到沙盒 config/（只补缺）。"""
    copied = []
    for _package, _rel, target in SEED_CONFIGS:
        dst = os.path.join(ROOT, "config", target)
        if os.path.exists(dst):
            continue
        text = default_config_text(target, ws_install=ws_install)
        if text is None:
            continue
        with open(dst, "w", encoding="utf-8", newline="\n") as fh:
            fh.write(text)
        copied.append(target)
    return copied


def snapshot_configs():
    """把沙盒 config/*.yaml 当前文本读入内存字典，供参数 A/B 对照后无损还原。"""
    snap = {}
    cfg_dir = os.path.join(ROOT, "config")
    if not os.path.isdir(cfg_dir):
        return snap
    for name in sorted(os.listdir(cfg_dir)):
        if name.endswith((".yaml", ".yml")):
            path = os.path.join(cfg_dir, name)
            try:
                with open(path, encoding="utf-8") as fh:
                    snap[name] = fh.read()
            except OSError:
                pass
    return snap


def restore_configs(snap):
    """原子写回由 snapshot_configs() 保存的配置文本。"""
    cfg_dir = os.path.join(ROOT, "config")
    os.makedirs(cfg_dir, exist_ok=True)
    for name, text in (snap or {}).items():
        path = os.path.join(cfg_dir, name)
        tmp = path + ".tmp"
        with open(tmp, "w", encoding="utf-8", newline="\n") as fh:
            fh.write(text)
        os.replace(tmp, path)


def restore_default_configs(ws_install=None):
    """将沙盒 config/*.yaml 恢复为出厂默认配置，返回恢复的文件名列表。"""
    cfg_dir = os.path.join(ROOT, "config")
    os.makedirs(cfg_dir, exist_ok=True)
    restored = []
    for _package, _rel, target in SEED_CONFIGS:
        text = default_config_text(target, ws_install=ws_install)
        if text is None:
            continue
        path = os.path.join(cfg_dir, target)
        tmp = path + ".tmp"
        with open(tmp, "w", encoding="utf-8", newline="\n") as fh:
            fh.write(text)
        os.replace(tmp, path)
        restored.append(target)
    return restored


def _flatten_yaml_scalars(data, prefix=""):
    out = {}
    if isinstance(data, dict):
        for k, v in data.items():
            sub = ("%s.%s" % (prefix, k)) if prefix else str(k)
            if isinstance(v, dict):
                out.update(_flatten_yaml_scalars(v, sub))
            elif isinstance(v, (bool, int, float, str)):
                out[sub] = v
    return out


def diff_params_from_default(ws_install=None):
    """对比沙盒 config/*.yaml 与出厂默认配置，返回 [(file, key, default, current), ...]。"""
    import yaml
    diffs = []
    cfg_dir = os.path.join(ROOT, "config")
    if not os.path.isdir(cfg_dir):
        return diffs
    for _package, _rel, target in SEED_CONFIGS:
        cur_path = os.path.join(cfg_dir, target)
        if not os.path.exists(cur_path):
            continue
        def_text = default_config_text(target, ws_install=ws_install)
        if def_text is None:
            continue
        try:
            with open(cur_path, encoding="utf-8") as fh:
                cur_data = yaml.safe_load(fh.read()) or {}
            def_data = yaml.safe_load(def_text) or {}
        except Exception:                               # noqa: BLE001
            continue
        cur_flat = _flatten_yaml_scalars(cur_data)
        def_flat = _flatten_yaml_scalars(def_data)
        for key, cval in sorted(cur_flat.items()):
            dval = def_flat.get(key)
            if dval != cval:
                short_key = key.rsplit(".", 1)[-1]
                diffs.append((target, short_key, dval, cval))
    return diffs


def write_templates(force=False):
    written = []
    for rel, text in TEMPLATES.items():
        path = os.path.join(ROOT, rel)
        if os.path.exists(path) and not force:
            continue
        os.makedirs(os.path.dirname(path), exist_ok=True)
        with open(path, "w", encoding="utf-8", newline="\n") as fh:
            fh.write(text)
        if rel.endswith(".sh"):
            os.chmod(path, 0o755)
        written.append(rel)
    return written


# --------------------------------------------------------------- 运行控制
def pid_file():
    return os.path.join(ROOT, "run.pid")


def read_pid():
    try:
        with open(pid_file(), encoding="utf-8") as fh:
            return int(fh.read().strip())
    except Exception:
        return None


def alive(pid):
    if not pid:
        return False
    try:
        os.kill(pid, 0)
        return True
    except OSError:
        return False


def _ancestor_pids():
    """收集当前进程及其祖先 PID，清理时绝不误杀自己或父终端/GUI。"""
    ancestors = {os.getpid()}
    if not os.path.isdir("/proc"):
        return ancestors
    cur = os.getpid()
    for _ in range(32):
        stat_path = "/proc/%d/stat" % cur
        try:
            with open(stat_path, encoding="utf-8", errors="replace") as fh:
                raw = fh.read()
            rparen = raw.rfind(")")
            if rparen < 0:
                break
            fields = raw[rparen + 2:].split()
            ppid = int(fields[1])
            if ppid <= 1 or ppid in ancestors:
                break
            ancestors.add(ppid)
            cur = ppid
        except Exception:
            break
    return ancestors


_SHELL_NAMES = ("bash", "sh", "zsh", "dash", "fish")
_LEGACY_NODE_TOKENS = (
    "fishbot_full_ws/install/",
    "mybot_sim/ws/install/",
    "mock_robot",
    "fault_bridge.py",
    "explore_node",
    "slip_node",
    "slip_executor",
    "cmd_mux",
    "slam_toolbox",
    "robot_state_publisher",
    "nav2_",
)


def _is_legacy_ros_cmdline(argv):
    """识别同一沙盒 domain 下未带 MYBOT_SIM=1 的遗留 ROS 节点，绝不误杀终端、GUI 或只读诊断命令。"""
    args = [str(a) for a in (argv or []) if a]
    if not args:
        return False
    exe = os.path.basename(args[0])
    if exe in _SHELL_NAMES or exe == "rviz2":
        return False
    joined = " ".join(args)
    if any(skip in joined for skip in ("sim_gui.py", "simcore.py", "bench.py", "rviz2")):
        return False
    # ros2 CLI：只清理会主动跑节点/发控制的 run/launch/topic pub，绝不误杀 echo/list/info 等只读命令
    ros2_idx = None
    for idx, part in enumerate(args):
        if os.path.basename(part) == "ros2":
            ros2_idx = idx
            break
    if ros2_idx is not None:
        sub = args[ros2_idx + 1:]
        if not sub:
            return False
        if sub[0] in ("run", "launch"):
            return True
        if len(sub) >= 2 and sub[0] == "topic" and sub[1] == "pub":
            return True
        return False
    return any(tok in joined for tok in _LEGACY_NODE_TOKENS)


def find_domain_pids(domain):
    """扫描带 MYBOT_SIM=1（或遗留 ROS 节点）且 ROS_DOMAIN_ID=<domain> 的沙盒进程；绝不碰 domain 0。"""
    target_domain = str(domain).strip()
    if not target_domain or target_domain == "0":
        return []
    if not os.path.isdir("/proc"):
        return []
    skip = _ancestor_pids()
    found = []
    for entry in os.listdir("/proc"):
        if not entry.isdigit():
            continue
        pid = int(entry)
        if pid in skip:
            continue
        env_path = "/proc/%d/environ" % pid
        try:
            with open(env_path, "rb") as fh:
                raw = fh.read()
        except OSError:
            continue
        items = raw.split(b"\x00")
        env_map = {}
        for item in items:
            if b"=" not in item:
                continue
            k, v = item.split(b"=", 1)
            if k in (b"ROS_DOMAIN_ID", b"MYBOT_SIM", b"MYBOT_SIM_ROOT"):
                env_map[k.decode("ascii", "ignore")] = v.decode("utf-8", "ignore")
        if env_map.get("ROS_DOMAIN_ID") != target_domain:
            continue
        if env_map.get("MYBOT_SIM") == "1":
            found.append(pid)
            continue
        try:
            with open("/proc/%d/cmdline" % pid, "rb") as fh:
                cmd_raw = fh.read()
            argv = [part.decode("utf-8", "ignore") for part in cmd_raw.split(b"\x00") if part]
        except OSError:
            continue
        if _is_legacy_ros_cmdline(argv):
            found.append(pid)
    return sorted(found)


def stop_processes_in_domain(domain):
    """按 SIGTERM -> SIGKILL 清理本沙盒 domain 的孤儿进程。"""
    pids = find_domain_pids(domain)
    if not pids:
        return [], []
    for pid in pids:
        try:
            os.kill(pid, signal.SIGTERM)
        except OSError:
            pass
    deadline = time.time() + 0.8
    while time.time() < deadline and find_domain_pids(domain):
        time.sleep(0.1)
    survivors = find_domain_pids(domain)
    for pid in survivors:
        try:
            os.kill(pid, signal.SIGKILL)
        except OSError:
            pass
    if survivors:
        time.sleep(0.2)
    return pids, find_domain_pids(domain)


def cleanup_domain(domain):
    """清理指定沙盒 domain 的残留进程与 ros2 daemon。"""
    stopped, left = stop_processes_in_domain(domain)
    env = child_env(domain, load_state().get("http_port", 8180))
    cmd = "source /opt/ros/humble/setup.bash && export ROS_DOMAIN_ID=%s && ros2 daemon stop" % shlex.quote(str(domain))
    try:
        subprocess.run(["bash", "-c", cmd], env=env, capture_output=True, timeout=15)
    except Exception:                           # noqa: BLE001
        pass
    return stopped, left


def build_scenario_command(script, domain=42):
    """根据场景脚本扩展名返回执行命令；支持 .sh、.launch.py 和普通 .py。"""
    if script.endswith(".sh"):
        return ["bash", script]
    if script.endswith(".launch.py"):
        inner = ros_env_prefix(domain) + '\nexec ros2 launch "$1"'
        return ["bash", "-c", inner, "_", script]
    return [sys.executable, script]


def do_init(args):
    state = load_state()
    ensure_dirs()
    alloc(state)
    save_state(state)
    ws_src = os.path.join(_ws_dir(), "src")
    if args.fresh or not os.listdir(ws_src):
        copy_src(args.src or SRC_DEFAULT)
    write_templates(force=args.fresh)
    seeded = seed_configs()
    if seeded:
        print("已放入示例参数文件：%s" % ", ".join(seeded))
    print("沙盒就绪：%s" % ROOT)
    print("  domain=%s  端口=%s" % (state["domain"], state["http_port"]))
    print("  场景 %d 个 / 故障 %d 个 / 参数文件 %d 个" % (
        len(list_scenarios()), len(list_faults()),
        len([n for n in os.listdir(os.path.join(ROOT, "config"))
             if n.endswith((".yaml", ".yml"))])))
    print("  下一步：python3 simcore.py run sim_explore.sh")


def do_run(args):
    ensure_dirs()
    state = load_state()
    alloc(state)
    save_state(state)
    scenarios_dir = os.path.realpath(os.path.join(ROOT, "scenarios"))
    if os.path.basename(args.scenario) != args.scenario:
        raise SystemExit("非法的场景名：%s" % args.scenario)
    script = os.path.join(ROOT, "scenarios", args.scenario)
    if not os.path.exists(script) or os.path.dirname(os.path.realpath(script)) != scenarios_dir:
        raise SystemExit("没有这个场景：%s" % args.scenario)
    if alive(read_pid()):
        raise SystemExit("已经有一个场景在跑（pid=%s），先 stop" % read_pid())

    stamp = time.strftime("%Y%m%d_%H%M%S")
    log_dir = os.path.join(ROOT, "logs", stamp)
    os.makedirs(log_dir, exist_ok=True)
    log_path = os.path.join(log_dir, "console.log")
    _snapshot(state, log_dir, args.scenario)

    command = build_scenario_command(script, domain=state["domain"])
    env = child_env(state["domain"], state["http_port"])
    with open(log_path, "w", encoding="utf-8") as log:
        proc = subprocess.Popen(
            command, cwd=_ws_dir(), env=env, stdout=log, stderr=subprocess.STDOUT,
            start_new_session=True)      # 独立进程组，方便整组收掉
    with open(pid_file(), "w", encoding="utf-8") as fh:
        fh.write(str(proc.pid))
    save_state(dict(state, last_scenario=args.scenario, last_run=stamp))
    print("已启动 pid=%s 场景=%s" % (proc.pid, args.scenario))
    print("  日志：%s" % log_path)
    return None


def _snapshot(state, log_dir, scenario):
    """快照：生效参数（合并后）+ 启用的故障 + 场景元信息。"""
    try:
        import yaml
        merged = {}
        cfg_dir = os.path.join(ROOT, "config")
        if os.path.isdir(cfg_dir):
            for name in sorted(os.listdir(cfg_dir)):
                if name.endswith((".yaml", ".yml")):
                    with open(os.path.join(cfg_dir, name), encoding="utf-8") as fh:
                        merged[name] = yaml.safe_load(fh) or {}
        with open(os.path.join(log_dir, "effective_params.yaml"), "w",
                  encoding="utf-8") as fh:
            yaml.safe_dump(merged, fh, allow_unicode=True, sort_keys=True)
    except Exception as error:               # noqa: BLE001
        print("快照参数失败（忽略）：%s" % error)

    faults_data = {}
    faults_path = os.path.join(ROOT, "faults.json")
    if os.path.exists(faults_path):
        try:
            with open(faults_path, encoding="utf-8") as fh:
                faults_data = json.load(fh) or {}
        except Exception:                       # noqa: BLE001
            faults_data = {}
    with open(os.path.join(log_dir, "faults.json"), "w", encoding="utf-8") as fh:
        json.dump(faults_data, fh, ensure_ascii=False, indent=2)

    with open(os.path.join(log_dir, "run.json"), "w", encoding="utf-8") as fh:
        json.dump({"scenario": scenario, "domain": state.get("domain"),
                   "http_port": state.get("http_port"),
                   "time": time.strftime("%Y-%m-%dT%H:%M:%S")},
                  fh, ensure_ascii=False, indent=2)


def do_stop(args):
    pid = read_pid()
    state = load_state()
    domain = state.get("domain", 42)
    if not alive(pid):
        print("没有在跑的场景")
        if os.path.exists(pid_file()):
            os.remove(pid_file())
        stopped, left = cleanup_domain(domain)
        if stopped:
            print("已顺带清理本沙盒残留进程：%d 个，剩余：%d" % (len(stopped), len(left)))
        return
    print("停止 pid=%s：SIGINT -> 等 2.5s -> SIGTERM -> SIGKILL" % pid)
    try:
        os.killpg(pid, signal.SIGINT)
    except OSError as error:
        print("发 SIGINT 失败：%s" % error)
    deadline = time.time() + 2.5
    while time.time() < deadline and alive(pid):
        time.sleep(0.1)
    if alive(pid):
        try:
            os.killpg(pid, signal.SIGTERM)
        except OSError:
            pass
        term_deadline = time.time() + 0.5
        while time.time() < term_deadline and alive(pid):
            time.sleep(0.1)
    if alive(pid):
        try:
            os.killpg(pid, signal.SIGKILL)
            print("已升级为 SIGKILL")
        except OSError as error:
            print("发 SIGKILL 失败：%s" % error)
    time.sleep(0.3)
    try:
        os.remove(pid_file())
    except OSError:
        pass
    stopped, left = cleanup_domain(domain)
    if stopped:
        print("已清理本沙盒残留进程：%s" % stopped)
    print("已停止。本沙盒残留相关进程：%d" % len(left))


def do_cleanup(args):
    state = load_state()
    domain = state.get("domain", 42)
    stopped, left = cleanup_domain(domain)
    print("清理 domain=%s：已停 %d 个，剩余 %d 个" % (domain, len(stopped), len(left)))


def do_rviz(args):
    ensure_dirs()
    state = load_state()
    alloc(state)
    save_state(state)
    domain = state.get("domain", 42)
    env = child_env(domain, state.get("http_port", 8180))
    cmd = build_rviz_command(domain)
    print("启动 RViz（ROS_DOMAIN_ID=%s）…" % domain)
    proc = subprocess.Popen(cmd, env=env, start_new_session=True)
    print("已拉起 pid=%s" % proc.pid)


def build_command_string(ws_dir, domain, packages=None):
    """构造 colcon build shell 命令（严禁 --symlink-install）。"""
    parts = [
        "source /opt/ros/humble/setup.bash",
        "export ROS_DOMAIN_ID=%s" % shlex.quote(str(domain)),
        "cd %s" % shlex.quote(ws_dir),
    ]
    if os.path.exists(os.path.expanduser("~/fishbot_full_ws/install/setup.bash")):
        parts.insert(1, 'source "$HOME/fishbot_full_ws/install/setup.bash"')
    cmd = "colcon build"
    if packages:
        cmd += " --packages-select " + " ".join(shlex.quote(p) for p in packages)
    parts.append(cmd)
    return " && ".join(parts)


def build_workspace(packages=None, on_line=None):
    """在沙盒里编译（不使用 --symlink-install），返回 (returncode, lines)。"""
    state = load_state()
    domain = state.get("domain", 42)
    port = state.get("http_port", 8180)
    env = child_env(domain, port)
    ws_dir = _ws_dir()
    src_dir = os.path.join(ws_dir, "src")
    if not os.path.isdir(src_dir) or not os.listdir(src_dir):
        msg = "沙盒源码目录为空：%s（先运行 sync-src 或 init）" % src_dir
        if on_line:
            on_line(msg)
        return 1, [msg]
    inner = build_command_string(ws_dir, domain, packages=packages)
    proc = subprocess.Popen(
        ["bash", "-c", inner],
        env=env,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
        errors="replace",
    )
    lines = []
    assert proc.stdout is not None
    for line in proc.stdout:
        text = line.rstrip("\r\n")
        lines.append(text)
        if on_line:
            on_line(text)
    rc = proc.wait()
    return rc, lines


def do_build(args):
    """在沙盒里编译（改过 ws/src 之后用）。"""
    packages = args.packages or []
    print("编译中：%s" % ("全部包" if not packages else " ".join(packages)))
    rc, lines = build_workspace(packages=packages)
    for line in lines[-16:]:
        print("  " + line)
    if rc != 0:
        print("编译失败（退出码 %d）" % rc)
        raise SystemExit(rc)
    print("编译完成")


def do_sync_src(args):
    ensure_dirs()
    count = copy_src(args.src or SRC_DEFAULT)
    print("同步完成（%d 个文件），如需生效请运行 build" % count)


def do_refresh_templates(args):
    ensure_dirs()
    written = write_templates(force=True)
    print("已更新 %d 个内置模板：%s" % (len(written), ", ".join(written)))


def clear_faults():
    """清空 faults.json（写入 {}），确保切回无故障状态。"""
    ensure_dirs()
    path = os.path.join(ROOT, "faults.json")
    tmp = path + ".tmp"
    with open(tmp, "w", encoding="utf-8") as fh:
        json.dump({}, fh, ensure_ascii=False, indent=2)
    os.replace(tmp, path)
    return path


def do_reset(args):
    do_stop(args)
    ws_dir = _ws_dir()
    for name in ("build", "install", "log"):
        shutil.rmtree(os.path.join(ws_dir, name), ignore_errors=True)
    shutil.rmtree(os.path.join(ROOT, "data"), ignore_errors=True)
    os.makedirs(os.path.join(ROOT, "data"), exist_ok=True)
    clear_faults()
    print("已清空编译产物、数据与故障配置（源码与场景保留）")


def do_list(args):
    print("场景：")
    for item in list_scenarios():
        print("  - %s" % item["name"])
    print("故障：")
    for item in list_faults():
        suffix = ("（%s）" % item["error"]) if item["error"] else ""
        print("  - %s  %s  topic=%s  args=%s%s"
              % (item["name"], item["label"], item["topic"] or "-",
                 item["args"] or {}, suffix))
    print("参数文件：")
    seen = []
    for row in list_params():
        if row["file"] not in seen:
            seen.append(row["file"])
    for name in seen:
        print("  - %s" % name)


def do_status(args):
    state = load_state()
    pid = read_pid()
    print("根目录：%s" % ROOT)
    print("domain=%s 端口=%s 上次场景=%s"
          % (state.get("domain"), state.get("http_port"),
             state.get("last_scenario") or "-"))
    print("运行中：%s" % ("是（pid=%s）" % pid if alive(pid) else "否"))


def main(argv=None):
    parser = argparse.ArgumentParser(prog="simcore")
    sub = parser.add_subparsers(dest="cmd", required=True)

    p_init = sub.add_parser("init", help="初始化沙盒")
    p_init.add_argument("--src", default=None, help="从哪个 src 复制")
    p_init.add_argument("--fresh", action="store_true", help="重来一遍")
    p_init.set_defaults(func=do_init)

    p_run = sub.add_parser("run", help="跑一个场景")
    p_run.add_argument("scenario")
    p_run.set_defaults(func=do_run)

    p_stop = sub.add_parser("stop", help="停止")
    p_stop.set_defaults(func=do_stop)

    p_cleanup = sub.add_parser("cleanup", help="清理本沙盒 domain 的残留进程与 daemon")
    p_cleanup.set_defaults(func=do_cleanup)

    p_rviz = sub.add_parser("rviz", help="在沙盒 domain 下启动 RViz")
    p_rviz.set_defaults(func=do_rviz)

    p_build = sub.add_parser("build", help="编译沙盒工作区")
    p_build.add_argument("packages", nargs="*", help="只编这些包")
    p_build.set_defaults(func=do_build)

    p_sync = sub.add_parser("sync-src", help="从仓库工作区同步源码到沙盒 ws/src（自动备份）")
    p_sync.add_argument("--src", default=None, help="源码目录，默认 ~/fishbot_full_ws/src")
    p_sync.set_defaults(func=do_sync_src)

    p_refresh = sub.add_parser("refresh-templates", help="覆盖更新内置场景与故障模板")
    p_refresh.set_defaults(func=do_refresh_templates)

    p_reset = sub.add_parser("reset", help="清编译产物")
    p_reset.set_defaults(func=do_reset)

    p_list = sub.add_parser("list", help="列出场景/故障/参数文件")
    p_list.set_defaults(func=do_list)

    p_status = sub.add_parser("status", help="状态")
    p_status.set_defaults(func=do_status)

    args = parser.parse_args(argv)
    args.func(args)
    return 0


if __name__ == "__main__":
    sys.exit(main() or 0)
