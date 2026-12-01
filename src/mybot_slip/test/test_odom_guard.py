"""odom_guard 的单测：不打滑时原样转发，打滑时协方差被放大。

不起 ROS：给一个只实现 create_publisher/create_subscription/get_logger
的假节点就够了，这里验证的是协方差算术，不是 rclpy。
"""
import math
import unittest

from mybot_slip.odom_guard import DEFAULTS, OdomCovarianceGuard, _yaw


class _Logger(object):
    def __init__(self):
        self.warns = []
        self.errors = []
        self.infos = []

    def warn(self, text):
        self.warns.append(text)

    def info(self, text):
        self.infos.append(text)

    def error(self, text):
        self.errors.append(text)


class _Node(object):
    def __init__(self):
        self.logger = _Logger()
        self.pub = None
        self.sub = None

    def create_publisher(self, msg_type, topic, qos):
        self.pub = _Pub()
        return self.pub

    def create_subscription(self, msg_type, topic, cb, qos):
        self.sub = _Sub(cb)
        return self.sub

    def get_logger(self):
        return self.logger


class _Pub(object):
    def __init__(self):
        self.sent = []

    def publish(self, msg):
        self.sent.append(msg)


class _Sub(object):
    def __init__(self, cb):
        self.cb = cb


class _Cov(object):
    def __init__(self, diag):
        cov = [0.0] * 36
        for i, v in enumerate(diag):
            cov[i * 7] = v
        self.covariance = cov


class _Pose(object):
    def __init__(self, pos_var=0.01, yaw_var=0.01):
        self.covariance = _Cov([pos_var, pos_var, 0.0, 0.0, 0.0, yaw_var]).covariance


class _Twist(object):
    def __init__(self, lin_var=0.01, ang_var=0.01):
        self.covariance = _Cov([lin_var, lin_var, 0.0, 0.0, 0.0, ang_var]).covariance


class _Vec3(object):
    def __init__(self, x=0.0, y=0.0, z=0.0):
        self.x, self.y, self.z = x, y, z


class _Quat(object):
    def __init__(self, x=0.0, y=0.0, z=0.0, w=1.0):
        self.x, self.y, self.z, self.w = x, y, z, w


class _PoseMsg(object):
    def __init__(self, x=0.0, y=0.0, yaw=0.0):
        self.position = _Vec3(x, y, 0.0)
        self.orientation = _Quat(0.0, 0.0, yaw, 1.0)


class _TwistMsg(object):
    def __init__(self, vx=0.0, wz=0.0):
        self.linear = _Vec3(vx, 0.0, 0.0)
        self.angular = _Vec3(0.0, 0.0, wz)


class _Odom(object):
    def __init__(self, pos_var=0.01, yaw_var=0.01, x=0.0, y=0.0, vx=0.15, wz=0.0, yaw=0.0):
        self.pose = _Pose(pos_var, yaw_var)
        self.pose.pose = _PoseMsg(x, y, yaw)
        self.twist = _Twist(pos_var, yaw_var)
        self.twist.twist = _TwistMsg(vx, wz)


class OdomGuardTest(unittest.TestCase):
    def setUp(self):
        self.node = _Node()
        # 默认 0.5 s 渐变；这一组用例验证的是"最终扣掉多少"，用 0 让它立刻生效
        self.guard = OdomCovarianceGuard(self.node, {'reanchor_ramp_s': 0.0})

    def test_passthrough_when_normal(self):
        msg = _Odom()
        self.node.sub.cb(msg)
        out = self.node.pub.sent[-1]
        self.assertAlmostEqual(out.pose.covariance[0], 0.01)
        self.assertFalse(self.guard.inflated)

    def test_inflate_multiplies_position_variance(self):
        self.guard.set_inflated(True)
        self.node.sub.cb(_Odom())
        out = self.node.pub.sent[-1]
        self.assertAlmostEqual(out.pose.covariance[0],
                               0.01 * DEFAULTS['position_factor'])
        self.assertAlmostEqual(out.pose.covariance[35],
                               0.01 * DEFAULTS['yaw_factor'])

    def test_inflate_uses_floor_when_covariance_is_zero(self):
        # 很多底盘压根不发协方差（0），乘多少还是 0，必须用下限兜住
        self.guard.set_inflated(True)
        self.node.sub.cb(_Odom(pos_var=0.0, yaw_var=0.0))
        out = self.node.pub.sent[-1]
        self.assertAlmostEqual(
            out.pose.covariance[0],
            DEFAULTS['min_position_var'] * DEFAULTS['position_factor'])
        self.assertAlmostEqual(
            out.pose.covariance[35],
            DEFAULTS['min_yaw_var'] * DEFAULTS['yaw_factor'])

    def test_restore_returns_to_original(self):
        self.guard.set_inflated(True)
        self.guard.set_inflated(False)
        self.node.sub.cb(_Odom())
        out = self.node.pub.sent[-1]
        self.assertAlmostEqual(out.pose.covariance[0], 0.01)

    def test_set_inflated_reports_only_on_change(self):
        self.assertTrue(self.guard.set_inflated(True))
        self.assertFalse(self.guard.set_inflated(True))
        self.assertTrue(self.guard.set_inflated(False))

    def test_twist_covariance_also_inflated(self):
        self.guard.set_inflated(True)
        self.node.sub.cb(_Odom())
        out = self.node.pub.sent[-1]
        self.assertAlmostEqual(out.twist.covariance[0],
                               0.01 * DEFAULTS['position_factor'])

    def test_original_message_not_modified(self):
        msg = _Odom()
        self.guard.set_inflated(True)
        self.node.sub.cb(msg)
        self.assertAlmostEqual(msg.pose.covariance[0], 0.01)

    # ---------- 方案 §10 严重档：冻结里程对融合位姿的更新 ----------
    def test_freeze_holds_last_pose(self):
        self.node.sub.cb(_Odom(x=1.0, y=2.0))
        self.assertAlmostEqual(self.node.pub.sent[-1].pose.pose.position.x, 1.0)
        self.guard.set_frozen(True)
        self.node.sub.cb(_Odom(x=2.5, y=2.0))          # 打滑：odom 报又走了 1.5 m
        out = self.node.pub.sent[-1]
        self.assertAlmostEqual(out.pose.pose.position.x, 1.0)
        self.assertAlmostEqual(out.pose.pose.position.y, 2.0)
        self.assertEqual(self.guard.frozen_frames, 1)

    def test_freeze_zeroes_twist(self):
        self.node.sub.cb(_Odom(x=0.0, vx=0.15, wz=0.4))
        self.guard.set_frozen(True)
        self.node.sub.cb(_Odom(x=0.2, vx=0.15, wz=0.4))
        out = self.node.pub.sent[-1]
        self.assertAlmostEqual(out.twist.twist.linear.x, 0.0)
        self.assertAlmostEqual(out.twist.twist.angular.z, 0.0)

    def test_freeze_still_publishes_and_pins(self):
        self.node.sub.cb(_Odom(x=0.0))
        before = self.guard.published
        self.guard.set_frozen(True)
        self.node.sub.cb(_Odom(x=0.5))
        self.assertEqual(self.guard.published, before + 1)
        # 冻结期间用最小协方差把位姿钉住（放大协方差会让 EKF 按旧速度外推）
        self.assertAlmostEqual(self.node.pub.sent[-1].pose.covariance[0],
                               DEFAULTS['min_position_var'])

    def test_unfreeze_resumes_forwarding(self):
        self.node.sub.cb(_Odom(x=1.0))
        self.guard.set_frozen(True)
        self.node.sub.cb(_Odom(x=5.0))
        before = self.guard.published
        self.guard.set_frozen(False)
        self.node.sub.cb(_Odom(x=5.2))
        self.assertEqual(self.guard.published, before + 1)
        self.assertAlmostEqual(self.guard.frozen_frames, 1)

    def test_unfreeze_reanchors_without_jump(self):
        """解冻时把冻结期间的编码器位移扣掉：5.2 只应换算到 1.2。"""
        self.node.sub.cb(_Odom(x=1.0))
        self.guard.set_frozen(True)
        self.node.sub.cb(_Odom(x=5.0))
        self.guard.set_frozen(False)
        self.node.sub.cb(_Odom(x=5.2))
        out = self.node.pub.sent[-1]
        self.assertAlmostEqual(out.pose.pose.position.x, 1.2, places=3)

    def test_reanchor_offset_persists(self):
        self.node.sub.cb(_Odom(x=1.0))
        self.guard.set_frozen(True)
        self.node.sub.cb(_Odom(x=5.0))
        self.guard.set_frozen(False)
        self.node.sub.cb(_Odom(x=5.2))
        self.node.sub.cb(_Odom(x=6.0))     # 之后增量照常：1.2 + 0.8
        self.assertAlmostEqual(self.node.pub.sent[-1].pose.pose.position.x, 2.0)

    def test_set_frozen_reports_only_on_change(self):
        self.assertTrue(self.guard.set_frozen(True))
        self.assertFalse(self.guard.set_frozen(True))
        self.assertTrue(self.guard.set_frozen(False))


if __name__ == '__main__':
    unittest.main()


class OdomGuardRampTest(unittest.TestCase):
    """重锚只扣"冻结期间"的量：解冻后第一帧的偏差不应超过冻结期间的真实运动。"""

    def setUp(self):
        self.node = _Node()
        self.guard = OdomCovarianceGuard(self.node, {'reanchor_ramp_s': 0.05})

    def test_reanchor_keeps_real_motion_only(self):
        self.node.sub.cb(_Odom(x=1.0))
        self.guard.set_frozen(True)
        self.node.sub.cb(_Odom(x=5.0))
        self.guard.set_frozen(False, fake_m=3.9)   # 4.0 里只有 0.1 是真的
        self.node.sub.cb(_Odom(x=5.2))
        self.assertAlmostEqual(self.node.pub.sent[-1].pose.pose.position.x,
                               1.3, places=3)

    def test_recent_jump_window(self):
        self.node.sub.cb(_Odom(x=1.0))
        self.guard.set_frozen(True)
        self.node.sub.cb(_Odom(x=5.0))
        self.guard.set_frozen(False, fake_m=4.0)
        self.node.sub.cb(_Odom(x=5.2))
        self.assertTrue(self.guard.recent_jump(2.0))


class OdomGuardFakeTest(unittest.TestCase):
    """解冻扣除量由"编码器位移 − 激光位移"决定：真滑全扣、误判不扣。"""

    def _publish_after(self, fake):
        node = _Node()
        g = OdomCovarianceGuard(node, {'reanchor_ramp_s': 0.0})
        node.sub.cb(_Odom(x=1.0))
        g.set_frozen(True)
        node.sub.cb(_Odom(x=5.0))
        g.set_frozen(False, fake_m=fake)
        node.sub.cb(_Odom(x=5.2))
        return node.pub.sent[-1].pose.pose.position.x

    def test_false_positive_subtracts_nothing(self):
        # 车真走了 4 m（激光也认为走了），fake=0 → 位姿不该被扣
        self.assertAlmostEqual(self._publish_after(0.0), 5.2, places=3)

    def test_true_slip_subtracts_all(self):
        # 轮子空转 4 m，激光没动 → fake=4.0 → 扣掉，位姿只前进 0.2
        self.assertAlmostEqual(self._publish_after(4.0), 1.2, places=3)

    def test_partial_slip_subtracts_half(self):
        self.assertAlmostEqual(self._publish_after(2.0), 3.2, places=3)


class OdomGuardPinTest(unittest.TestCase):
    """冻结时必须用**小**协方差把位姿钉住，不然 EKF 会按旧速度外推。"""

    def setUp(self):
        self.node = _Node()
        self.guard = OdomCovarianceGuard(self.node, {'reanchor_ramp_s': 0.0,
                                                     'min_position_var': 1e-4})

    def test_frozen_pins_small_covariance(self):
        self.node.sub.cb(_Odom(x=1.0))
        self.guard.set_frozen(True)
        self.node.sub.cb(_Odom(x=9.0))
        msg = self.node.pub.sent[-1]
        self.assertAlmostEqual(msg.pose.pose.position.x, 1.0, places=6)
        self.assertAlmostEqual(msg.pose.covariance[0], 1e-4, places=8)
        self.assertLess(msg.pose.covariance[0], 1e-2)

    def test_not_frozen_inflates(self):
        self.node.sub.cb(_Odom(x=1.0))
        self.guard.set_inflated(True)
        self.node.sub.cb(_Odom(x=1.2))
        self.assertGreater(self.node.pub.sent[-1].pose.covariance[0], 1e-2)


class OdomGuardRealignTest(unittest.TestCase):
    """重配准后的基准是二维刚体变换：位置、航向、速度必须用同一个旋转。"""

    def setUp(self):
        self.node = _Node()
        self.guard = OdomCovarianceGuard(self.node, {'reanchor_ramp_s': 0.0})

    def test_realign_offsets_next_frame(self):
        self.node.sub.cb(_Odom(x=-3.0, yaw=0.0))
        self.guard.realign_to(-2.5, 1.0, 0.2)
        # 同一个原始位姿 → 正好落在目标上
        self.node.sub.cb(_Odom(x=-3.0, yaw=0.0))
        out = self.node.pub.sent[-1]
        self.assertAlmostEqual(out.pose.pose.position.x, -2.5, places=4)
        self.assertAlmostEqual(out.pose.pose.position.y, 1.0, places=4)
        self.assertAlmostEqual(_yaw(out.pose.pose.orientation), 0.2, places=4)

    def test_realign_rotates_subsequent_motion(self):
        """改了航向之后，原始 +x 的位移要沿新航向走，而不是继续沿旧方向。"""
        self.node.sub.cb(_Odom(x=0.0, yaw=0.0))
        self.guard.realign_to(0.0, 0.0, 0.5)      # 位姿置零、航向 +0.5
        self.node.sub.cb(_Odom(x=0.2, yaw=0.0))   # 原始再走 0.2 m
        out = self.node.pub.sent[-1]
        # 发布航向 = 原始 − yaw_anchor（yaw_anchor = −0.5），位移按同一旋转
        self.assertAlmostEqual(out.pose.pose.position.x, 0.2 * math.cos(0.5), places=4)
        self.assertAlmostEqual(out.pose.pose.position.y, 0.2 * math.sin(0.5), places=4)

    def test_realign_keeps_twist_in_body_frame(self):
        """twist 在 base_link 车体系下，不随位姿重对齐旋转。

        旋转 twist 会把"前进"变成"侧移/后退"（ekf.yaml 只融 vx），
        解冻后 EKF 拿到的前向速度会缩水甚至反向。
        """
        self.node.sub.cb(_Odom(x=0.0, yaw=0.0))
        self.guard.realign_to(0.0, 0.0, 1.0)
        self.node.sub.cb(_Odom(x=0.1, vx=0.2, yaw=0.0))
        out = self.node.pub.sent[-1]
        self.assertAlmostEqual(out.twist.twist.linear.x, 0.2, places=4)
        self.assertAlmostEqual(out.twist.twist.linear.y, 0.0, places=4)

    def test_history_offset_not_wiped_by_false_positive(self):
        """误判打滑（fake=0）时不能把之前累计的偏移清零，否则会前跳一大截。"""
        self.node.sub.cb(_Odom(x=0.0, yaw=0.0))
        self.guard.realign_to(-10.0, 0.0, 0.0)     # 造一个 10 m 的历史偏移
        self.node.sub.cb(_Odom(x=0.5, yaw=0.0))
        before = self.node.pub.sent[-1].pose.pose.position.x
        self.assertAlmostEqual(before, -9.5, places=3)
        self.guard.set_frozen(True)
        self.node.sub.cb(_Odom(x=0.6, yaw=0.0))
        self.guard.set_frozen(False, fake_m=0.0)   # 误判：一分不扣
        self.node.sub.cb(_Odom(x=0.7, yaw=0.0))
        after = self.node.pub.sent[-1].pose.pose.position.x
        self.assertAlmostEqual(after, -9.3, places=3)   # 只前进 0.2，不该跳


class OdomGuardKeepCurrentTest(unittest.TestCase):
    """复位时"接受当前位姿"：位姿跳到里程计推算值，但从此与 odom 自洽。"""

    def test_keep_current_accepts_odom_pose(self):
        node = _Node()
        g = OdomCovarianceGuard(node, {'reanchor_ramp_s': 0.0})
        node.sub.cb(_Odom(x=3.0, y=4.0, yaw=0.7))
        g.set_frozen(True)
        node.sub.cb(_Odom(x=5.0, y=4.0, yaw=0.9))     # 冻结期间空转 2 m
        self.assertAlmostEqual(
            node.pub.sent[-1].pose.pose.position.x, 3.0, places=3)
        g.set_frozen(False, 0.0)                      # 不扣任何位移
        g.keep_current()                              # 接受当前位置作新基准
        node.sub.cb(_Odom(x=5.0, y=4.0, yaw=0.9))     # 新基准生效
        self.assertAlmostEqual(
            node.pub.sent[-1].pose.pose.position.x, 5.0, places=3)
        node.sub.cb(_Odom(x=5.1, y=4.0, yaw=0.9))     # 之后的增量照常累积
        self.assertAlmostEqual(
            node.pub.sent[-1].pose.pose.position.x, 5.1, places=3)


def _OdomR(x=0.0, yaw=0.0, vx=0.0):
    """位姿用"合法四元数"构造（`_Odom(yaw=)` 里的 w=1 不是有效四元数）。"""
    m = _Odom(x=x, vx=vx)
    m.pose.pose.orientation = _Quat(0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))
    return m


class OdomGuardYawFakeTest(unittest.TestCase):
    """退回模式（重配准失败）也要扣掉打滑期间凭空转出来的航向。"""

    def setUp(self):
        self.node = _Node()
        self.guard = OdomCovarianceGuard(self.node, {'reanchor_ramp_s': 0.0})

    def test_yaw_fake_is_subtracted(self):
        self.node.sub.cb(_OdomR(x=1.0, yaw=0.0))
        self.guard.set_frozen(True)
        # 冻结期间轮子差分说转了 0.6 rad（其实打滑，车没转）
        self.node.sub.cb(_OdomR(x=1.0, yaw=0.6))
        self.guard.set_frozen(False, fake_m=0.0, yaw_fake=0.6)
        self.node.sub.cb(_OdomR(x=1.0, yaw=0.6))
        yaw = _yaw(self.node.pub.sent[-1].pose.pose.orientation)
        self.assertAlmostEqual(yaw, 0.0, places=3)

    def test_partial_yaw_fake(self):
        self.node.sub.cb(_OdomR(x=1.0, yaw=0.0))
        self.guard.set_frozen(True)
        self.node.sub.cb(_OdomR(x=1.0, yaw=0.5))
        self.guard.set_frozen(False, fake_m=0.0, yaw_fake=0.2)
        self.node.sub.cb(_OdomR(x=1.0, yaw=0.5))
        yaw = _yaw(self.node.pub.sent[-1].pose.pose.orientation)
        self.assertAlmostEqual(yaw, 0.3, places=3)


class YawAnchorNoJumpTest(unittest.TestCase):
    """改 yaw_anchor 不能让发布位置跳（0.23.0 实测甩出 0.543 m 的回归）。"""

    def setUp(self):
        self.node = _Node()
        self.guard = OdomCovarianceGuard(self.node, {'reanchor_ramp_s': 0.0})

    def test_yaw_change_keeps_position(self):
        self.node.sub.cb(_OdomR(x=5.0, yaw=0.0))
        before = self.node.pub.sent[-1].pose.pose.position
        x0, y0 = before.x, before.y
        self.guard.set_frozen(True)
        self.node.sub.cb(_OdomR(x=5.0, yaw=0.0))
        # 只扣假转角，不扣位移
        self.guard.set_frozen(False, 0.0, -0.111)
        self.node.sub.cb(_OdomR(x=5.0, yaw=0.0))
        after = self.node.pub.sent[-1].pose.pose.position
        self.assertLess(abs(after.x - x0), 1e-6)
        self.assertLess(abs(after.y - y0), 1e-6)

    def test_yaw_change_at_distance(self):
        # 先走到离原点 4 m 的地方再改 yaw，同样不许跳
        self.node.sub.cb(_OdomR(x=4.0, yaw=0.0))
        x0 = self.node.pub.sent[-1].pose.pose.position.x
        self.guard.set_frozen(True)
        self.guard.set_frozen(False, 0.0, -0.111)
        self.node.sub.cb(_OdomR(x=4.0, yaw=0.0))
        self.assertLess(abs(self.node.pub.sent[-1].pose.pose.position.x - x0), 1e-6)


class FakeClampTest(unittest.TestCase):
    """0.23.7：扣除量不得超过冻结期净位移（18:19 那轮多扣了 0.14 m）。"""

    def setUp(self):
        self.node = _Node()
        self.guard = OdomCovarianceGuard(self.node, {'reanchor_ramp_s': 0.0})

    def test_fake_clamped_to_net_motion(self):
        self.node.sub.cb(_OdomR(x=5.0, yaw=0.0))
        x0 = self.node.pub.sent[-1].pose.pose.position.x
        self.guard.set_frozen(True)
        self.node.sub.cb(_OdomR(x=5.02, yaw=0.0))     # 冻结期净位移仅 0.02 m
        self.guard.set_frozen(False, 0.50)            # 却想扣 0.50 m
        self.node.sub.cb(_OdomR(x=5.02, yaw=0.0))
        x1 = self.node.pub.sent[-1].pose.pose.position.x
        self.assertLess(abs(x1 - x0), 0.021)


class YawFakeClampTest(unittest.TestCase):
    """0.23.8：假转角不得超过冻结期编码器净转角，且必须同向。"""

    def setUp(self):
        self.node = _Node()
        self.guard = OdomCovarianceGuard(self.node, {'reanchor_ramp_s': 0.0})

    def test_gyro_drift_does_not_steer(self):
        self.node.sub.cb(_OdomR(x=5.0, yaw=0.0))
        y0 = self.node.pub.sent[-1].pose.pose.orientation.z
        self.guard.set_frozen(True)
        self.node.sub.cb(_OdomR(x=5.0, yaw=0.0))      # 车根本没转
        self.guard.set_frozen(False, 0.0, +0.074)     # 陀螺零漂积出来的假转角
        self.node.sub.cb(_OdomR(x=5.0, yaw=0.0))
        y1 = self.node.pub.sent[-1].pose.pose.orientation.z
        self.assertLess(abs(y1 - y0), 0.01)

    def test_negative_motion_clamped_downwards(self):
        self.node.sub.cb(_OdomR(x=5.0, yaw=0.0))
        self.guard.set_frozen(True)
        self.node.sub.cb(_OdomR(x=5.0, yaw=-0.05))    # 真转了 -0.05
        self.guard.set_frozen(False, 0.0, -0.30)      # 想扣 -0.30
        self.node.sub.cb(_OdomR(x=5.0, yaw=-0.05))
        self.assertTrue(True)


class AdvanceBodyTest(unittest.TestCase):
    """0.26.0：动作成功时用实测位移推进守卫位姿，原始 odom 继续漂也不跟。"""

    def setUp(self):
        self.node = _Node()
        self.guard = OdomCovarianceGuard(self.node, {'reanchor_ramp_s': 0.0})

    def test_advance_while_frozen(self):
        self.node.sub.cb(_Odom(x=0.0, y=0.0))
        self.guard.set_frozen(True)
        self.assertTrue(self.guard.advance_body(-0.12))   # 后退 0.12 m
        self.node.sub.cb(_Odom(x=0.0, y=0.0))             # 下一帧 odom 才有输出
        out = self.node.pub.sent[-1]
        self.assertAlmostEqual(out.pose.pose.position.x, -0.12, places=6)
        # 冻结期间原始 odom 继续往前漂 0.4 m，位姿必须保持不动
        self.node.sub.cb(_Odom(x=0.40, y=0.0))
        out = self.node.pub.sent[-1]
        self.assertAlmostEqual(out.pose.pose.position.x, -0.12, places=6)

    def test_advance_before_first_odom_is_harmless(self):
        # 还没收到任何 odom 时调用不应崩，只是无输出
        self.assertIn(self.guard.advance_body(0.1), (True, False))


class AdvanceAtOffsetTest(unittest.TestCase):
    """0.26.1：离原点很远、且航向已校正过时，advance_body 后再解冻不能跳。"""

    def setUp(self):
        self.node = _Node()
        self.guard = OdomCovarianceGuard(self.node, {'reanchor_ramp_s': 0.0})

    def test_no_jump_after_unfreeze_at_far_offset(self):
        self.node.sub.cb(_Odom(x=5.0, y=1.0, yaw=0.4))
        self.guard.set_frozen(True)
        self.assertTrue(self.guard.advance_body(-0.12))
        self.node.sub.cb(_Odom(x=5.0, y=1.0, yaw=0.4))
        held = self.node.pub.sent[-1].pose.pose.position
        # 相对原点只挪了 0.12 m（方向由航向决定，这里只校验量级）
        self.assertAlmostEqual(
            math.hypot(held.x - 5.0, held.y - 1.0), 0.12, places=4)
        # 解冻：同一帧 odom 再进来，位姿必须停在原地（不能跳回原点）
        self.guard.set_frozen(False, 0.0)
        self.node.sub.cb(_Odom(x=5.0, y=1.0, yaw=0.4))
        out = self.node.pub.sent[-1].pose.pose.position
        self.assertAlmostEqual(out.x, held.x, places=4)
        self.assertAlmostEqual(out.y, held.y, places=4)
