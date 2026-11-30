"""方案 §10：按打滑严重程度分三档处理编码器里程。

- **轻度**（疑似）：原样转发，只把协方差放大，降低融合权重；
- **持续/严重**（确认打滑、恢复动作执行中）：**冻结**——位姿保持最后一帧
  好值、速度清零，EKF 看到"没动"，融合位姿就不再跟着打滑漂，TF 仍然连续；
- **激光与 IMU 也不可信**：同上冻结，并由节点上报、停车待人工（保守模式）。

方案原文要求「SLAM 和 TF 不中断」，所以任何一档都照发消息，只是内容不同；
不像"停止发 odom"那样会把 EKF 饿死、把 TF 拉断。
"""
import copy
import time

DEFAULTS = {
    'enabled': True,
    'in_topic': '/odom',
    'out_topic': '/odom_guarded',
    # 解冻重锚不再一帧跳到位：在这么多秒里把偏移渐变过去，
    # 免得 EKF 看到一个 1 m 级的位姿台阶（会在地图上留下拖尾）
    'reanchor_ramp_s': 0.5,
    # 打滑时把位置方差放大多少倍（标准差约放大 sqrt(100)=10 倍）
    'position_factor': 100.0,
    'yaw_factor': 100.0,
    # 原来的协方差若是 0（很多底盘不发），放大 0 还是 0，给个下限
    'min_position_var': 1e-4,
    'min_yaw_var': 1e-4,
}


class OdomCovarianceGuard(object):
    def __init__(self, node, params=None):
        p = dict(DEFAULTS)
        if params:
            p.update({k: v for k, v in params.items() if v is not None})
        self.p = p
        self.node = node
        self._inflated = False
        self._frozen = False
        self._last_pose = None
        self._offset = (0.0, 0.0)
        self._offset_yaw = 0.0
        self._reanchor_pending = False
        self._ramp = None
        self.last_jump_m = 0.0
        self.last_jump_at = 0.0
        self.published = 0
        self.frozen_frames = 0
        # ROS 消息类型延迟导入：单测（不 source ROS）也能验证协方差算术
        from nav_msgs.msg import Odometry
        from rclpy.qos import QoSProfile
        self._pub = node.create_publisher(
            Odometry, p['out_topic'], QoSProfile(depth=20))
        node.create_subscription(Odometry, p['in_topic'], self._on_odom,
                                 QoSProfile(depth=20))

    @property
    def inflated(self):
        return self._inflated

    @property
    def frozen(self):
        return self._frozen

    @property
    def ramping(self):
        """重锚偏移是否还在渐变中（这期间写进地图就会留拖尾）。"""
        return self._ramp is not None

    def recent_jump(self, span_s=1.0):
        """最近 span_s 秒内是否刚做过重锚。"""
        return (self.last_jump_at > 0.0
                and (time.monotonic() - self.last_jump_at) <= span_s)

    def subscriber_count(self):
        """有几路在听 /odom_guarded。为 0 说明 EKF 还在听 /odom，这层防护是空转。"""
        try:
            return int(self._pub.get_subscription_count())
        except Exception:                            # noqa: BLE001
            return -1

    def set_inflated(self, want):
        """异常状态置 True；回到 NORMAL 置 False。"""
        want = bool(want)
        if want == self._inflated:
            return False
        self._inflated = want
        self.node.get_logger().warn(
            '编码器里程协方差：%s（位置 ×%.0f，偏航 ×%.0f）'
            % ('放大，降低融合权重' if want else '恢复正常',
               self.p['position_factor'], self.p['yaw_factor']))
        return True

    def set_frozen(self, want, fake_m=None):
        """方案 §10 严重档：冻结里程对融合位姿的更新（位姿保持、速度清零）。

        `fake_m`：解冻时"应当扣掉多少米"（真打滑的距离）。
        判据层用"编码器位移 − 激光位移"算出它，这样：
          * 真打滑（轮子转、车没动）→ fake ≈ 编码器位移 → 照扣；
          * 误判（车真走了）→ fake ≈ 0 → 一分不扣，不会把真实运动抹掉。
        传 None 时退回旧行为（把冻结期间编码器的位移全扣掉）。
        """
        want = bool(want)
        if want == self._frozen:
            return False
        self._frozen = want
        if want:
            self.node.get_logger().warn(
                '编码器里程：冻结（保持最后一帧位姿、速度清零，TF 仍然连续），'
                '位姿改由 IMU/激光维持')
        else:
            self._pending_fake = fake_m
            self.node.get_logger().warn('编码器里程：解冻，恢复正常转发')
            self._reanchor_pending = True
        return True

    def _on_odom(self, msg):
        out = copy.deepcopy(msg)
        if self._frozen and self._last_pose is not None:
            # 位姿保持：EKF 的 odom0 是靠相邻两帧的位姿差算速度的，
            # 位姿不动 → 速度 0 → 融合位姿不再跟着打滑往前走。
            out.pose.pose.position.x = self._last_pose.position.x
            out.pose.pose.position.y = self._last_pose.position.y
            out.pose.pose.position.z = self._last_pose.position.z
            out.pose.pose.orientation = copy.deepcopy(self._last_pose.orientation)
            out.twist.twist.linear.x = 0.0
            out.twist.twist.linear.y = 0.0
            out.twist.twist.linear.z = 0.0
            out.twist.twist.angular.x = 0.0
            out.twist.twist.angular.y = 0.0
            out.twist.twist.angular.z = 0.0
            self.frozen_frames += 1
        else:
            if getattr(self, '_realign', None) is not None:
                self._apply_realign(out)
            else:
                self._apply_offset(out)
            self._last_pose = copy.deepcopy(out.pose.pose)
        if self._frozen:
            # 冻结时反过来：把"钉住不放"的位姿用**小协方差**送出去。
            # 原来这里也走 _inflate，协方差放大 100 倍后 EKF 基本无视这条
            # 观测，于是继续按上一帧速度外推——实测冻结 2 s 就白了 0.28 m，
            # 解冻时才弹回来，正是"还是会计算错误位姿"的来源。
            self._pin(out)
        elif self._inflated:
            self._inflate(out)
        self._pub.publish(out)
        self.published += 1

    def realign_to(self, x, y, yaw):
        """把位姿基准直接对齐到给定值（下一帧生效，无渐变）。

        用法：解冻时用"冻结前参考帧 ⊕ 激光重配准净位移"算出真实位姿，
        既抹掉冻结前滑偏，也补回恢复期的真实运动（含航向）。
        """
        self._realign = (float(x), float(y), float(yaw))

    def _apply_realign(self, out):
        rx = out.pose.pose.position.x
        ry = out.pose.pose.position.y
        ryaw = _yaw(out.pose.pose.orientation)
        tx, ty, tyaw = self._realign
        self._realign = None
        # 已经按真实位姿对齐过了，别再让"解冻重锚"在同一帧再扣一次
        self._reanchor_pending = False
        self._pending_fake = None
        # 约定：发布值 = 原始值 − offset，所以 offset 取"原始 − 目标"
        self._offset = (rx - tx, ry - ty)
        self._offset_yaw = _wrap(ryaw - tyaw)
        self._ramp = None
        self.last_jump_m = span_of(self._offset)
        self.last_jump_at = time.monotonic()
        out.pose.pose.position.x -= self._offset[0]
        out.pose.pose.position.y -= self._offset[1]
        _set_yaw(out.pose.pose.orientation,
                 _wrap(ryaw - self._offset_yaw))

    def _apply_offset(self, out):
        """解冻后的第一帧：记下要把打滑期间攒下的位移扣掉多少。

        不扣的话，EKF 会在解冻那一帧看到一个 1 m 级的位姿跳变，融合位姿直接
        瞬移、地图上留一条拖尾。扣的方式有两种：
        - `reanchor_ramp_s > 0`：在几十毫秒里把偏移渐变过去（默认 0.5 s）；
        - `reanchor_ramp_s == 0`：一帧跳到位（旧行为）。
        """
        p = out.pose.pose.position
        if self._reanchor_pending and self._last_pose is not None:
            self._reanchor_pending = False
            to = (p.x - self._last_pose.position.x,
                  p.y - self._last_pose.position.y)
            fake = self._pending_fake
            self._pending_fake = None
            if fake is not None:
                # 只扣"确认为假位移"的那部分：真打滑时 fake≈编码器位移（全扣），
                # 误判时 fake≈0（一分不扣），避免把真实运动当假位移抹掉。
                span = (to[0] ** 2 + to[1] ** 2) ** 0.5
                if span > 1e-9:
                    scale = max(0.0, min(1.0, float(fake) / span))
                    to = (to[0] * scale, to[1] * scale)
            delta = (to[0] - self._offset[0], to[1] - self._offset[1])
            # 航向也要对齐：恢复动作里原地转过身，只补平移会在解冻瞬间留一个
            # 航向台阶，下一帧扫描就贴歪（"两张图"就是这么来的）。
            to_yaw = _wrap(_yaw(out.pose.pose.orientation)
                           - _yaw(self._last_pose.orientation))
            if fake is not None and span_of(to) > 1e-9:
                span = span_of(to)
                to_yaw *= max(0.0, min(1.0, float(fake) / span))
            delta_yaw = _wrap(to_yaw - self._offset_yaw)
            self.last_jump_m = (delta[0] ** 2 + delta[1] ** 2) ** 0.5
            self.last_jump_at = time.monotonic()
            ramp = float(self.p.get('reanchor_ramp_s') or 0.0)
            if ramp <= 0.0:
                self._offset = to
                self._offset_yaw = to_yaw
                self._ramp = None
            else:
                self._ramp = {'from': self._offset, 'to': to,
                              'from_yaw': self._offset_yaw, 'to_yaw': to_yaw,
                              't0': self.last_jump_at, 'span': ramp}
            self.node.get_logger().warn(
                '编码器里程：解冻后重锚，扣掉打滑期间累计的 %.2f m / %.2f m / %.3f rad'
                '（判定为假位移 %.2f m；%.1f s 内渐变）'
                % (delta[0], delta[1], delta_yaw,
                   -1.0 if fake is None else float(fake),
                   max(ramp, 0.0)))
        self._step_ramp()
        p.x -= self._offset[0]
        p.y -= self._offset[1]
        if abs(self._offset_yaw) > 1e-9:
            _set_yaw(out.pose.pose.orientation,
                     _wrap(_yaw(out.pose.pose.orientation) - self._offset_yaw))

    def _step_ramp(self):
        if self._ramp is None:
            return
        k = (time.monotonic() - self._ramp['t0']) / max(self._ramp['span'], 1e-3)
        if k >= 1.0:
            self._offset = self._ramp['to']
            self._offset_yaw = self._ramp['to_yaw']
            self._ramp = None
            return
        f, t = self._ramp['from'], self._ramp['to']
        self._offset = (f[0] + (t[0] - f[0]) * k, f[1] + (t[1] - f[1]) * k)
        fy, ty = self._ramp['from_yaw'], self._ramp['to_yaw']
        self._offset_yaw = _wrap(fy + _wrap(ty - fy) * k)

    def _pin(self, msg):
        """冻结期间的观测：位姿固定、速度为零、协方差取最小值（让 EKF 认）。"""
        p = self.p
        cov = list(msg.pose.covariance)
        if len(cov) == 36:
            cov[0] = cov[7] = p['min_position_var']
            cov[35] = p['min_yaw_var']
            msg.pose.covariance = cov
        tcov = list(msg.twist.covariance)
        if len(tcov) == 36:
            tcov[0] = p['min_position_var']
            tcov[35] = p['min_yaw_var']
            msg.twist.covariance = tcov

    def _inflate(self, msg):
        p = self.p
        cov = list(msg.pose.covariance)
        if len(cov) == 36:
            pvar = max(cov[0], p['min_position_var']) * p['position_factor']
            qvar = max(cov[7], p['min_position_var']) * p['position_factor']
            yvar = max(cov[35], p['min_yaw_var']) * p['yaw_factor']
            cov[0] = cov[7] = pvar
            cov[35] = yvar
            msg.pose.covariance = cov
        tcov = list(msg.twist.covariance)
        if len(tcov) == 36:
            vvar = max(tcov[0], p['min_position_var']) * p['position_factor']
            wvar = max(tcov[35], p['min_yaw_var']) * p['yaw_factor']
            tcov[0] = vvar
            tcov[35] = wvar
            msg.twist.covariance = tcov


def _wrap(a):
    """把角度折到 (-pi, pi]。"""
    import math
    a = math.fmod(a + math.pi, 2.0 * math.pi)
    if a < 0:
        a += 2.0 * math.pi
    return a - math.pi


def _yaw(q):
    """四元数取偏航角（只处理平面运动）。"""
    import math
    x, y, z, w = q.x, q.y, q.z, q.w
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def _set_yaw(q, yaw):
    """只改偏航角，其余分量清零（里程计是平面位姿）。"""
    import math
    q.x = 0.0
    q.y = 0.0
    q.z = math.sin(yaw / 2.0)
    q.w = math.cos(yaw / 2.0)


def span_of(v):
    return (v[0] ** 2 + v[1] ** 2) ** 0.5
