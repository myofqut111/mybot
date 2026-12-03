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


if __name__ == '__main__':
    unittest.main()
