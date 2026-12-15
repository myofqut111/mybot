# -*- coding: utf-8 -*-
"""node.py 的静态契约：这些坑真机上踩过，不能再回去。"""
import io
import os
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
NODE = os.path.join(os.path.dirname(HERE), "mybot_explore", "node.py")
YAML = os.path.join(os.path.dirname(HERE), "config", "explore.yaml")


def _read():
    with io.open(NODE, encoding="utf-8") as fh:
        return fh.read()


class ShadowingTest(unittest.TestCase):
    def test_spin_client_is_not_named_spin(self):
        """self._spin = ActionClient(...) 会把 _spin() 方法遮住，真机炸过。"""
        src = _read()
        self.assertNotIn("self._spin = ", src)
        self.assertIn("self._spin_client", src)

    def test_tick_is_wrapped(self):
        """定时器回调必须包一层异常兜底，否则 traceback 只打到终端。"""
        src = _read()
        self.assertIn("def _tick_once", src)
        self.assertIn("def _tick(self):", src)
        tick = src.split("def _tick(self):", 1)[1].split("def _tick_once", 1)[0]
        self.assertIn("try:", tick)
        self.assertIn("except Exception", tick)
        self.assertIn("traceback.format_exc()", tick)


class SlipWiringTest(unittest.TestCase):
    """打滑检测必须真的接在开车循环里，且短墙只在两处出现。"""

    def test_check_slip_called_from_tick(self):
        src = _read()
        self.assertIn("self._check_slip(now, pose)", src)
        self.assertIn("slip_mod.SlipDetector(", src)

    def test_slip_params_declared(self):
        src = _read()
        self.assertIn("for key, value in slip_mod.DEFAULTS.items():", src)
        self.assertIn("'keepout_radius_m'", src)

    def test_wall_stamped_in_grid_and_clean_map(self):
        src = _read()
        self.assertEqual(src.count("blocked_mod.stamp_wall("), 2)

    def test_keepout_only_affects_selection(self):
        """禁试区只塞进 blacklist，不许写进地图。"""
        src = _read()
        self.assertIn("self._explorer.blacklist.append(", src)

    def test_yaml_has_slip_block(self):
        path = os.path.join(os.path.dirname(HERE), "config", "explore.yaml")
        with io.open(path, encoding="utf-8") as fh:
            text = fh.read()
        for key in ("slip_enabled", "slip_scan_near_m", "blocked_wall_len_m",
                    "keepout_radius_m", "blocked_file"):
            self.assertIn(key, text)


if __name__ == "__main__":
    unittest.main()

class GateContractTest(unittest.TestCase):
    """门控接线：不许再出现"整段暂停建图"的写法。"""

    @classmethod
    def setUpClass(cls):
        cls.node = io.open(NODE, encoding='utf-8').read()
        cls.yaml = io.open(YAML, encoding='utf-8').read()

    def test_no_permanent_pause(self):
        self.assertNotIn('保持暂停', self.node,
                         '不允许把"保持暂停"当成终态：那样地图会永久冻结')
        self.assertNotIn('PauseSrv', self.node, '暂停服务已被扫描门控取代')

    def test_gate_wired(self):
        self.assertIn('_close_gate', self.node)
        self.assertIn('_open_gate', self.node)
        self.assertIn("declare_parameter('scan_gate_enabled'", self.node)
        self.assertIn('scan_gate_enabled', self.yaml)

    def test_home_settle_params_shipped(self):
        self.assertIn('home_settle_s', self.yaml)
        self.assertIn('home_timeout_s', self.yaml)


class ImportContractTest(unittest.TestCase):
    """静态检查：用了哪个消息类型，就必须 import。

    真机上踩过：node.py 里 create_publisher(Bool, ...) 却没 import Bool，
    单测全绿、一启动就 NameError 退出（mock 一跑立刻暴露）。
    """

    def test_message_types_are_imported(self):
        import re
        src = _read()
        used = set(re.findall(
            r'create_(?:publisher|subscription)\(\s*([A-Z][A-Za-z0-9_]*)', src))
        used |= set(re.findall(r'\b([A-Z][A-Za-z0-9_]*)\.Goal\(\)', src))
        self.assertTrue(used, '没找到任何消息类型用法？')
        for name in sorted(used):
            pattern = r'from [\w.]+ import [^\n]*\b%s\b' % name
            self.assertRegex(src, pattern, '用到了 %s 却没有 import' % name)


class SlipPauseContractTest(unittest.TestCase):
    """探索必须能被 slip 的 S2/S3/S4 暂停，且暂停取消不被记成失败。"""

    def test_subscribes_slip_state(self):
        src = _read()
        self.assertIn("declare_parameter('slip_state_topic'", src)
        self.assertIn("declare_parameter('slip_pause_states', 'S2,S3,S4')", src)
        self.assertIn("self._on_slip_state", src)
        self.assertIn("def _on_slip_state(self, msg):", src)

    def test_pause_state_excludes_s1(self):
        """S1 是疑似观察，NAV_ALLOWED 仍放行，不该打断当前 frontier。"""
        src = _read()
        self.assertIn("'S2,S3,S4'", src)
        self.assertNotIn("'S1,S2,S3,S4'", src)

    def test_cancelled_goal_not_counted_as_failure(self):
        src = _read()
        body = src.split("def _on_goal_result(self, future):", 1)[1].split("\n    def ", 1)[0]
        self.assertIn("_paused_by_slip", body)
        self.assertIn("不计入失败", body)
        # 暂停分支必须 return，不能落到底下的 on_navigation_result(False)
        self.assertLess(body.index("_paused_by_slip"), body.index("on_navigation_result"))

    def test_selection_paused(self):
        src = _read()
        body = src.split("def _tick_once(self):", 1)[1].split("\n    def ", 1)[0]
        self.assertIn("if self._paused_by_slip:", body)
        self.assertIn("self._resume_after", body)
        self.assertLess(body.index("if self._paused_by_slip:"),
                        body.index("self._explorer.step("))


class KeepoutThresholdTest(unittest.TestCase):
    """同一片踩中 2 次才永久拉黑；重启要恢复历史禁试区；S2 也要计数。"""

    def test_threshold_used(self):
        src = _read()
        self.assertIn("blocked_mod.should_persist(", src)
        self.assertIn("self._blocked_persist_hits", src)

    def test_first_hit_does_not_ban(self):
        src = _read()
        # 旧写法：一踩中就 append，第一次偶然蹭到也会把正常通道封死
        self.assertNotIn(
            "self._explorer.blacklist.append((spot['x'], spot['y']))", src)
        body = src.split("def _record_keepout(", 1)[1].split("\n    def ", 1)[0]
        self.assertIn("should_persist", body)
        self.assertIn("if enough:", body)

    def test_seed_keepouts_on_start(self):
        src = _read()
        self.assertIn("def _seed_keepouts(", src)
        # 初始化一次、每次 start 再灌一次（Explorer 会重建，黑名单会丢）
        self.assertGreaterEqual(src.count("self._seed_keepouts()"), 2)

    def test_s2_records_keepout(self):
        src = _read()
        self.assertIn("def _record_slip_keepout(", src)
        self.assertIn("if state == 'S2':", src)
        self.assertIn("self._record_slip_keepout(state)", src)
        body = src.split("def _record_slip_keepout(", 1)[1].split("\n    def ", 1)[0]
        # 老检测器开着时它自己会记，不能重复计数
        self.assertIn("slip_enabled", body)
        # self._pose 是方法，不调它拿到的是绑定方法对象，pose[0] 会炸
        self.assertIn("self._pose()", body)
        self.assertNotIn("pose = self._pose\n", body)


class SpinAndLifecycleContractTest(unittest.TestCase):
    """Spin 相对角、取消转圈/在途目标、重启清标志、pose 为 None 防护。"""

    def test_spin_target_yaw_is_relative(self):
        src = _read()
        body = src.split("def _spin_step(self):", 1)[1].split("\n    def ", 1)[0]
        self.assertIn("goal.target_yaw = float(self._spin_delta)", body)
        self.assertNotIn("_wrap_angle(", body)

    def test_cancel_goal_also_cancels_spin_and_pending_goal(self):
        src = _read()
        body = src.split("def _cancel_goal(self):", 1)[1].split("\n    def ", 1)[0]
        self.assertIn("self._spin_handle", body)
        self.assertIn("self._spin_left = 0", body)
        self.assertIn("self._cancel_pending_goal = True", body)

    def test_on_slip_state_resets_explorer_on_pause(self):
        src = _read()
        body = src.split("def _on_slip_state(self, msg):", 1)[1].split("\n    def ", 1)[0]
        self.assertIn("self._explorer.on_slip_paused(", body)

    def test_on_start_resets_done_and_save_flags(self):
        src = _read()
        body = src.split("def _on_start(self, request, response):", 1)[1].split("\n    def ", 1)[0]
        self.assertIn("self._done_logged = False", body)
        self.assertIn("self._saved_once = False", body)

    def test_on_map_restamps_walls_and_poses_guarded(self):
        src = _read()
        map_body = src.split("def _on_map(self, msg):", 1)[1].split("\n    def ", 1)[0]
        self.assertIn("self._stamp_wall_into(self._grid, segment)", map_body)
        blk_body = src.split("def _on_blocked(self, now, pose, result):", 1)[1].split("\n    def ", 1)[0]
        self.assertIn("if pose is None:", blk_body)
        slip_body = src.split("def _on_slip_confirmed(self, now, pose, result):", 1)[1].split("\n    def ", 1)[0]
        self.assertIn("if pose is None:", slip_body)

    def test_no_handle_id_leak_and_nav_epoch_guards_inflight_goals(self):
        src = _read()
        resp_body = src.split("def _on_goal_response(self, future, epoch=None):", 1)[1].split("\n    def ", 1)[0]
        self.assertNotIn("_slip_cancelled_handles.add", resp_body)
        self.assertIn("self._nav_epoch", resp_body)
        spin_resp = src.split("def _on_spin_response(self, future, epoch=None):", 1)[1].split("\n    def ", 1)[0]
        self.assertNotIn("_slip_cancelled_handles.add", spin_resp)
        start_body = src.split("def _on_start(self, request, response):", 1)[1].split("\n    def ", 1)[0]
        self.assertIn("self._nav_epoch += 1", start_body)
        self.assertIn("self._cancel_pending_goal = bool(self._pending_goal)", start_body)


class MarkerFilterContractTest(unittest.TestCase):
    """RViz 前沿标记必须与真实选点口径一致，且探索完成后清空。"""

    def test_publish_markers_uses_find_candidates_and_clears_when_finished(self):
        src = _read()
        body = src.split("def _publish_markers(", 1)[1].split("\n    def ", 1)[0]
        self.assertIn("self._explorer.finished()", body)
        self.assertIn("self._explorer.find_candidates(", body)
        self.assertIn("grid.contains(", body)


