# -*- coding: utf-8 -*-
"""0.27.10 修复项的纯 Python 回归单测（无需 rclpy 即可运行）。"""
import ast
import os
import sys
import types
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, ROOT)

from mybot_slip import state as state_mod  # noqa: E402
from mybot_slip import trusted as trusted_mod  # noqa: E402


def _read(rel):
    with open(os.path.join(ROOT, rel), encoding='utf-8') as fh:
        return fh.read()


class LaunchPackageNameTest(unittest.TestCase):
    def test_launch_matches_package_dir_name(self):
        import re
        src = _read(os.path.join('launch', 'slip.launch.py'))
        pkg = os.path.basename(ROOT)
        pkgs = re.findall(r"package='([^']+)'", src)
        self.assertEqual(pkgs, [pkg, pkg, pkg])


class ExecutorContractTest(unittest.TestCase):
    def setUp(self):
        self.src = _read(os.path.join('mybot_slip', 'slip_executor.py'))

    def test_syntax_valid(self):
        ast.parse(self.src)

    def test_scan_uses_best_effort_qos(self):
        self.assertIn("create_subscription(LaserScan, get('scan_topic'), self._on_scan, qos)", self.src)

    def test_on_scan_supports_go_and_probe_with_angles(self):
        body = self.src.split('def _on_scan(self, msg):', 1)[1].split('\n    def ', 1)[0]
        self.assertIn("('back', 'go', 'probe')", body)
        self.assertIn("'angle_min'", body)
        self.assertIn("'angle_increment'", body)

    def test_abort_handled_before_running_reject(self):
        body = self.src.split('def _on_action(self, msg):', 1)[1].split('\n    def ', 1)[0]
        self.assertLess(body.index("if kind == 'abort':"), body.index("if self.status == RUNNING:"))

    def test_escape_does_not_degrade_scan_to_odom(self):
        body = self.src.split('def _tick(self):', 1)[1].split('\n    def ', 1)[0]
        self.assertIn("(self.action or {}).get('kind') in ('back', 'go')", body)
        self.assertNotIn("('back', 'go', 'probe') \\\n                and self.measure == 'scan'", body)
        self.assertIn("(self.action or {}).get('kind') != 'escape' or self._imu_last is None", body)


class SlipNodeContractTest(unittest.TestCase):
    def setUp(self):
        self.src = _read(os.path.join('mybot_slip', 'slip_node.py'))

    def test_syntax_valid(self):
        ast.parse(self.src)

    def test_freeze_calls_set_frozen_after_pull_back(self):
        block = self.src.split('if severe and not self._frozen_prev:', 1)[1].split(
            'elif not severe and self._frozen_prev:', 1)[0]
        self.assertIn('self._pull_back_on_freeze()', block)
        self.assertIn('self.odom_guard.set_frozen(True)', block)
        self.assertLess(block.index('self._pull_back_on_freeze()'),
                        block.index('self.odom_guard.set_frozen(True)'))

    def test_reset_uses_ros_clock_and_dict_params(self):
        body = self.src.split('def _on_reset_request(self, request, response):', 1)[1].split(
            '\n    def ', 1)[0]
        self.assertNotIn('time.monotonic', body)
        self.assertNotIn("self.p('reset_hold_s')", body)
        self.assertNotIn('self.machine.p(', body)
        self.assertIn('self.machine.request_reset(self._now())', body)

    def test_probe_admission_carries_action_type(self):
        # _step_check 发出 probe 时 verdict['type'] 是 None，节点必须补足 type 再过准入
        self.assertIn("if kind == 'probe' and not (verdict or {}).get('type'):", self.src)
        clean_verdict = {'slip': False, 'type': None, 'usable': True, 'ratios': {}}
        ok_raw, _ = trusted_mod.check_admission(
            clean_verdict, state=trusted_mod.S0, scan_ok=True, imu_ok=True)
        self.assertFalse(ok_raw)
        patched = dict(clean_verdict, type='LINEAR_SLIP')
        ok_patched, _ = trusted_mod.check_admission(
            patched, state=trusted_mod.S0, scan_ok=True, imu_ok=True)
        self.assertTrue(ok_patched)

    def test_dispatch_forwards_yaw_rate(self):
        body = self.src.split('def _dispatch(self, action):', 1)[1].split('\n    def ', 1)[0]
        self.assertIn("'yaw_rate': action.get('yaw_rate')", body)

    def test_on_report_blocked_back_dispatches_escape_dict_and_checks_scan_frames(self):
        body = self.src.split('def _on_report(self, msg):', 1)[1].split('\n    def ', 1)[0]
        self.assertNotIn("self.machine.last_action = 'escape'", body)
        self.assertIn('self._pending_dispatch = dict(esc_act)', body)
        self.assertIn("rep.get('scan_used') or rep.get('scan_frames')", body)
        self.assertIn("done_act.get('action') == 'abort'", body)
        self.assertIn("done_act.get('action') == 'replan'", body)

    def test_on_report_blocked_back_populates_pending_dispatch_and_escape_dict(self):
        # 构造最小 fake SlipNode 验证 _on_report 行为逻辑
        import json as _json
        fake = types.SimpleNamespace()
        fake._action_id = 7
        fake._now = lambda: 10.0
        fake.get_logger = lambda: types.SimpleNamespace(
            warn=lambda *_: None, info=lambda *_: None, error=lambda *_: None)
        fake.machine = state_mod.SlipStateMachine({'confirm_window_s': 0.0})
        fake.machine.state = state_mod.RECOVERY
        fake.machine.type = 'LINEAR_SLIP'
        fake.machine.pending_action = {'action': 'back'}
        fake.machine.last_action = {'action': 'back'}
        fake._frozen_prev = False
        fake.odom_guard = None
        fake._last_action = {'action': 'back', 'distance': 0.12}
        fake._back_min_move = 0.03
        fake._back_blocked_until = 0.0
        fake._pending_dispatch = None

        msg = types.SimpleNamespace(data=_json.dumps({
            'id': 7, 'kind': 'back', 'ok': False, 'moved': 0.0,
            'blocked': True, 'why': '后方有障碍',
        }))
        # 直接按源码编译执行 _on_report 方法体，避免引入 rclpy 依赖
        src = _read(os.path.join('mybot_slip', 'slip_node.py'))
        node_ast = ast.parse(src)
        cls_node = [n for n in node_ast.body if isinstance(n, ast.ClassDef) and n.name == 'SlipNode'][0]
        fn_node = [n for n in cls_node.body if isinstance(n, ast.FunctionDef) and n.name == '_on_report'][0]
        mod_ast = ast.Module(body=[fn_node], type_ignores=[])
        ns = {}
        exec(compile(mod_ast, '<_on_report>', 'exec'), {'json': _json}, ns)
        ns['_on_report'](fake, msg)

        self.assertIsInstance(fake.machine.last_action, dict)
        self.assertEqual(fake.machine.last_action.get('action'), 'escape')
        self.assertEqual(fake._pending_dispatch.get('action'), 'escape')
        self.assertGreater(fake.machine.action_deadline, 10.0)


if __name__ == '__main__':
    unittest.main()
