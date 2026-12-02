"""slip_node._pull_back_on_freeze 的单测（情况 A：进冻结当场回拉）。

不起 ROS：用 SlipNode.__new__ 跳过 __init__，只塞这个方法用到的几个属性，
验证的是"判据 + 副作用顺序"，不是 rclpy。
"""
import unittest

from mybot_slip import slip_node as sn


class _Logger(object):
    def __init__(self):
        self.warns = []

    def warn(self, msg):
        self.warns.append(msg)

    def info(self, msg):
        pass

    def error(self, msg):
        pass


class _Guard(object):
    def __init__(self):
        self.realigned = []
        self.frozen = []

    def realign_to(self, x, y, yaw):
        self.realigned.append((x, y, yaw))
        return True

    def set_frozen(self, flag):
        self.frozen.append(flag)


def _node(pose, ref, odom_dist=1.0, laser_dist=0.4):
    node = sn.SlipNode.__new__(sn.SlipNode)
    node._pose = pose
    node._ref_pose = ref
    node._odom_dist = odom_dist
    node._laser_dist = laser_dist
    node._track_gate = False
    node._frozen_snap = (0.0, 0.0)
    node.odom_guard = _Guard()
    node._logger = _Logger()
    node.get_logger = lambda: node._logger
    node._set_pose_calls = []
    node._call_set_pose = lambda x, y, yaw, cov: node._set_pose_calls.append((x, y, yaw, cov))
    return node


class PullBackOnFreezeTest(unittest.TestCase):
    def test_small_offset_does_nothing(self):
        node = _node(pose=(0.02, 0.01, 0.02), ref=(0.0, 0.0, 0.0))
        self.assertIsNone(node._pull_back_on_freeze())
        self.assertEqual(node.odom_guard.realigned, [])
        self.assertEqual(node._set_pose_calls, [])
        self.assertFalse(node._track_gate)
        self.assertEqual(node._frozen_snap, (0.0, 0.0))

    def test_position_gap_pulls_back(self):
        node = _node(pose=(0.30, 0.40, 0.0), ref=(0.0, 0.0, 0.0))
        gap, dyaw = node._pull_back_on_freeze()
        self.assertAlmostEqual(gap, 0.5, places=6)
        self.assertAlmostEqual(dyaw, 0.0, places=6)
        self.assertEqual(node.odom_guard.realigned, [(0.0, 0.0, 0.0)])
        self.assertEqual(node._set_pose_calls, [(0.0, 0.0, 0.0, 1.0)])
        self.assertTrue(node._track_gate)
        # _frozen_snap 必须从当前时刻起算，否则解冻会二次扣除
        self.assertEqual(node._frozen_snap, (1.0, 0.4))
        self.assertEqual(len(node._logger.warns), 1)
        self.assertIn("进冻结当场回拉", node._logger.warns[0])

    def test_yaw_gap_alone_pulls_back(self):
        node = _node(pose=(0.0, 0.0, 0.20), ref=(0.0, 0.0, 0.0))
        gap, dyaw = node._pull_back_on_freeze()
        self.assertAlmostEqual(gap, 0.0, places=6)
        self.assertAlmostEqual(dyaw, 0.20, places=6)
        self.assertEqual(node.odom_guard.realigned, [(0.0, 0.0, 0.0)])
        self.assertTrue(node._track_gate)

    def test_yaw_wraps_around(self):
        # 179° 与 -179° 只差 2°，不能被当成 358° 触发
        node = _node(pose=(0.0, 0.0, 3.1241), ref=(0.0, 0.0, 3.1590))
        self.assertIsNone(node._pull_back_on_freeze())
        self.assertEqual(node.odom_guard.realigned, [])

    def test_missing_reference_is_harmless(self):
        node = _node(pose=(1.0, 1.0, 0.0), ref=None)
        self.assertIsNone(node._pull_back_on_freeze())
        self.assertEqual(node.odom_guard.realigned, [])

    def test_missing_pose_is_harmless(self):
        node = _node(pose=None, ref=(0.0, 0.0, 0.0))
        self.assertIsNone(node._pull_back_on_freeze())


if __name__ == "__main__":
    unittest.main()
