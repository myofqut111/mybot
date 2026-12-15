# -*- coding: utf-8 -*-
"""mock_robot 的打滑模拟：参数存在、轮子与真车分开积分。

沙盒里要演"轮子在转、车不动"，就必须让 /odom 与 /scan 走两套位姿：
真车位姿喂 tf/scan/amcl，轮子位姿喂 odom。这两行一旦被合并回去，
打滑场景就永远是"正常"，mybot_slip 也就没东西可判。
"""
import io
import os
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.join(os.path.dirname(HERE), 'mybot_console', 'mock_robot.py')


def _read():
    with io.open(SRC, encoding='utf-8') as handle:
        return handle.read()


class MockSlipTest(unittest.TestCase):
    def test_params_declared(self):
        src = _read()
        self.assertIn("declare_parameter('slip_ratio'", src)
        self.assertIn("declare_parameter('slip_after_s'", src)

    def test_truth_scaled_by_ratio(self):
        src = _read()
        self.assertIn("vx * (1.0 - ratio)", src)

    def test_odom_integrates_full_command(self):
        src = _read()
        self.assertIn(
            "self._odom_pose = mock_world.step(self._odom_pose, vx, wz, dt)",
            src)
        self.assertIn("self._publish_odom(stamp, self._odom_pose, vx, wz)", src)

    def test_sandbox_isolation_params_declared_and_guarded(self):
        import ast
        src = _read()
        for param in (
            'publish_map_tf',
            'publish_odom_tf',
            'enable_fake_nav',
            'publish_costmaps',
            'publish_amcl',
        ):
            self.assertIn(
                "declare_parameter('%s', True)" % param,
                src,
            )
        self.assertIn("if self._odom_tf_enabled:", src)
        self.assertIn("if self._map_tf_enabled:", src)
        self.assertIn("if self._costmaps_enabled", src)
        self.assertIn("if self._amcl_enabled", src)
        self.assertIn("if self._fake_nav_enabled", src)

        # 确保 MockRobot 上没有实例属性与方法同名（防止类似 _publish_amcl 被 bool 覆盖）
        tree = ast.parse(src)
        mock_cls = next(
            n for n in tree.body
            if isinstance(n, ast.ClassDef) and n.name == 'MockRobot'
        )
        methods = {n.name for n in mock_cls.body if isinstance(n, ast.FunctionDef)}
        attrs = set()
        for node in ast.walk(mock_cls):
            if isinstance(node, ast.Assign):
                for tgt in node.targets:
                    if (isinstance(tgt, ast.Attribute)
                            and isinstance(tgt.value, ast.Name)
                            and tgt.value.id == 'self'):
                        attrs.add(tgt.attr)
        self.assertEqual(methods & attrs, set(),
                         'MockRobot 实例属性与方法同名冲突：%s' % (methods & attrs))

    def test_rviz_viz_publishers_declared(self):
        src = _read()
        for topic in ('/sim/truth_path', '/sim/odom_path', '/plan', '/sim/markers'):
            self.assertIn(topic, src)
        self.assertIn('self._publish_viz', src)
        self.assertIn('self._publish_map()', src)


if __name__ == '__main__':
    unittest.main()
