"""方案 §10：按打滑严重程度分三档处理编码器里程。

- **轻度**（疑似）：原样转发，只把协方差放大，降低融合权重；
- **持续/严重**（确认打滑、恢复动作执行中）：**冻结**——位姿保持最后一帧
  好值、速度清零，EKF 看到"没动"，融合位姿就不再跟着打滑漂，TF 仍然连续；
- **激光与 IMU 也不可信**：同上冻结，并由节点上报、停车待人工（保守模式）。

方案原文要求「SLAM 和 TF 不中断」，所以任何一档都照发消息，只是内容不同；
不像"停止发 odom"那样会把 EKF 饿死、把 TF 拉断。

⚠ 位姿映射用**二维刚体基准**，不是"减一个平移量"：

    guard = guard_anchor ⊕ R(−yaw_anchor) · (raw − raw_anchor)
    yaw   = raw_yaw − yaw_anchor

只做 `x -= dx` 而单独改 yaw 是错的：航向被改过之后，原始 /odom 的位移仍
沿旧航向增长，pose 与 twist 会指向不同方向，EKF 每走一步都在自相矛盾。
twist 的 (vx, vy) 也必须跟着旋转，否则速度矢量和位姿的朝向对不上。
"""
import copy
import math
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
    # 解冻跳变自检容差：实际跳变与"原始净位移 − 扣除"差超过这么多才报错
    'jump_check_tol': 0.05,
    # 由本节点广播 odom → base_link（开启时 launch 必须同时把 EKF 的
    # publish_tf 关掉，否则两个广播者打架、RViz 里位姿会来回跳）
    'publish_tf': False,
}


def _rot(x, y, a):
    """把向量 (x, y) 绕原点旋转 a（rad）。"""
    c, s = math.cos(a), math.sin(a)
    return (c * x - s * y, s * x + c * y)


class OdomCovarianceGuard(object):
    def __init__(self, node, params=None):
        p = dict(DEFAULTS)
        if params:
            p.update({k: v for k, v in params.items() if v is not None})
        self.p = p
        self.node = node
        self._inflated = False
        self._frozen = False
        # 二维刚体基准：raw_anchor ↔ guard_anchor，附带固定偏航差
        self._raw_anchor = (0.0, 0.0)
        self._guard_anchor = (0.0, 0.0)
        self._yaw_anchor = 0.0
        self._last_raw = None          # 最近一帧原始 /odom 的 (x, y, yaw)
        self._freeze_raw = None        # 冻结那一刻的原始位姿
        self._last_pose = None         # 最近一帧发布出去的位姿
        self._ramp = None              # 残余偏移（保证切换瞬间连续）
        self._zero_twist_once = False
        self.last_jump_m = 0.0
        self.last_jump_yaw = 0.0
        self.last_jump_at = 0.0
        self._jump_check = None
        self.published = 0
        self.frozen_frames = 0
        # ROS 消息类型延迟导入：单测（不 source ROS）也能验证算术
        from nav_msgs.msg import Odometry
        from rclpy.qos import QoSProfile
        self._pub = node.create_publisher(
            Odometry, p['out_topic'], QoSProfile(depth=20))
        node.create_subscription(Odometry, p['in_topic'], self._on_odom,
                                 QoSProfile(depth=20))
        # 可选：由本节点发 odom → base_link。
        # 冻结时位姿不动、解冻跳一次，RViz/slam/nav2 看到的就是"可信位姿"，
        # 不会出现"检测器说冻住了、TF 却在动"的两套说法。
        self._tf_pub = None
        self._tf_cls = None
        if bool(p.get('publish_tf')):
            from geometry_msgs.msg import TransformStamped
            from tf2_ros import TransformBroadcaster
            self._tf_cls = TransformStamped
            self._tf_pub = TransformBroadcaster(node)
            node.get_logger().info(
                '协方差守门：由本节点广播 odom→base_link（EKF 的 publish_tf 必须为 false）')

    # ---------- 状态 ----------

    @property
    def inflated(self):
        return self._inflated

    @property
    def frozen(self):
        return self._frozen

    @property
    def ramping(self):
        """重锚残余是否还在渐变中（这期间写进地图就会留拖尾）。"""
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

    def set_frozen(self, want, fake_m=None, yaw_fake=None, fake_cap=None):
        """方案 §10 严重档：冻结里程对融合位姿的更新（位姿保持、速度清零）。

        `fake_m`：解冻时"应当扣掉多少米"（真打滑的距离），只作用在**本次冻结
        期间新增的原始位移**上，不碰历史基准。
        `yaw_fake`：解冻时"应当扣掉多少弧度"（旋转打滑凭空转出来的角度）。
        """
        want = bool(want)
        if want == self._frozen:
            return False
        self._frozen = want
        if want:
            self._freeze_raw = self._last_raw
            self.node.get_logger().warn(
                '编码器里程：冻结（保持最后一帧位姿、速度清零，TF 仍然连续），'
                '位姿改由 IMU/激光维持')
        else:
            # 扣除量不能超过冻结期的实际净位移：
            # 距离累加器（_odom_dist 走的是 |v|·dt 积分）会把"来回蹭"也算进
            # 去，而重锚只前移了真正的净位移。18:19 那轮因此扣了 0.161 m，
            # 实际冻结期净位移只有 0.024 m → 位姿被凭空拉了 0.138 m。
            # 例外：调用方明确给了上限（冻结起点回溯到 S1 窗起点时，上限是那段
            # 编码器累计路程），就按调用方的口径来——否则"确认前已积进去的
            # 0.13~0.21 m"会被 net 封顶免掉，解冻后位姿依旧是错的。
            fz = getattr(self, '_freeze_raw', None)
            if fake_m is not None and fz is not None and fake_cap is None:
                cur = self._last_raw
                net = math.hypot(cur[0] - fz[0], cur[1] - fz[1])
                if fake_m > net + 1e-6:
                    self.node.get_logger().warn(
                        '扣除量 %.2f m 超过冻结期净位移 %.2f m，按净位移封顶'
                        % (fake_m, net))
                    fake_m = net
            if fake_m is not None and fake_cap is not None:
                if fake_m > fake_cap + 1e-6:
                    self.node.get_logger().warn(
                        '扣除量 %.2f m 超过本段编码器累计 %.2f m，按累计封顶'
                        % (fake_m, fake_cap))
                    fake_m = fake_cap
            # 假转角同理：冻结期编码器净转角就是上限，而且必须同向——
            # 陀螺零漂会积出"车没转、陀螺说转了"的假值（0.074 rad），
            # 再把它扣到航向上等于拿漂移反向掰车头。
            if yaw_fake is not None and fz is not None:
                d_yaw = _wrap(self._last_raw[2] - fz[2])
                if d_yaw >= 0.0:
                    clamped = min(max(float(yaw_fake), 0.0), d_yaw)
                else:
                    clamped = max(min(float(yaw_fake), 0.0), d_yaw)
                if abs(clamped - float(yaw_fake)) > 1e-6:
                    self.node.get_logger().warn(
                        '假转角 %.3f rad 超出冻结期净转角 %.3f rad，按净转角封顶'
                        % (float(yaw_fake), d_yaw))
                yaw_fake = clamped
            self.reanchor(fake_m, yaw_fake=yaw_fake)
            self._zero_twist_once = True
            self.node.get_logger().warn('编码器里程：解冻，恢复正常转发')
        return True

    # ---------- 基准操作 ----------

    def rebase_freeze(self):
        """把冻结期净位移的参考点前移到当前帧。

        恢复动作成功（激光确认真退到位）时调用：动作造成的位移是真实位移，
        解冻时不该再被"净位移封顶"当成打滑扣掉，所以 `_freeze_raw` 也要跟着
        前移，否则封顶口径和 slip_node 的 `_frozen_snap` 对不上。
        """
        if self._freeze_raw is None or self._last_raw is None:
            return False
        self._freeze_raw = self._last_raw
        return True

    def advance_body(self, dx, dy=0.0):
        """把守卫位姿沿车体 x/y 推进一段**实测**位移（冻结期间也生效）。

        用法：恢复动作成功、执行器用激光/陀螺量出"车真的挪了 dx"，就把
        守卫的锚点往前推到真实位置。这样冻结期间不信任原始里程计（动作自己
        打滑也污染不了 /tf），但仍能把动作造成的真实位移补进位姿。

        关键：锚点必须跟着**当前发布位姿**走。0.26.0 的第一版只给旧锚点
        加上 ddx，一旦车已经离原点很远（比如 x=5.0），解冻后 `_map_pose`
        会把 5 米全丢掉，车瞬间跳回原点附近。0.26.1 修正。
        """
        raw = self._last_raw
        # 当前发布位姿（优先取冻结期间保持的那一帧）
        if self._last_pose is not None:
            gx = float(self._last_pose.position.x)
            gy = float(self._last_pose.position.y)
            gyaw = _yaw(self._last_pose.orientation)
        elif raw is not None:
            gx, gy, gyaw = self._map_pose(raw)
        else:
            return False
        ddx, ddy = _rot(dx, dy, gyaw)
        self._guard_anchor = (gx + ddx, gy + ddy)
        if raw is not None:
            # 航向基准保留现有校正量：offset = 原始航向 − 守卫航向
            self._raw_anchor = (raw[0], raw[1])
            self._yaw_anchor = _wrap(raw[2] - gyaw)
            if self._freeze_raw is not None:
                self._freeze_raw = raw
        self._ramp = None
        # 冻结期间发布的是 _last_pose，锚点变了它必须同步（否则下一帧被覆盖）
        if self._last_pose is not None:
            self._last_pose.position.x = gx + ddx
            self._last_pose.position.y = gy + ddy
        fp = getattr(self, '_freeze_pose', None)
        if fp is not None:
            try:
                fp.position.x = gx + ddx
                fp.position.y = gy + ddy
            except AttributeError:
                pass
        return True

    def realign_to(self, x, y, yaw):
        """把位姿基准直接对齐到给定值（下一帧生效）。

        用法：解冻时用"冻结前参考帧 ⊕ 激光重配准净位移"算出真实位姿，
        既抹掉冻结前滑偏，也补回恢复期的真实运动（含航向）。
        """
        raw = self._last_raw
        if raw is None:
            return False
        self._raw_anchor = (raw[0], raw[1])
        self._guard_anchor = (float(x), float(y))
        self._yaw_anchor = _wrap(raw[2] - float(yaw))
        self._ramp = None
        self._freeze_raw = None
        # 冻结/解冻时对外发的就是 _last_pose：不同步刷新它，当场回拉不会反映到 /tf
        if self._last_pose is not None:
            self._last_pose.position.x = float(x)
            self._last_pose.position.y = float(y)
            self._last_pose.orientation.z = math.sin(float(yaw) * 0.5)
            self._last_pose.orientation.w = math.cos(float(yaw) * 0.5)
        self.last_jump_m = span_of((raw[0] - x, raw[1] - y))
        self.last_jump_at = time.monotonic()
        return True

    def reanchor(self, fake_m=None, yaw_fake=None):
        """解冻重锚：把"假位移"从基准里扣掉，且只扣本次冻结期间的量。

        做法是把 raw_anchor 沿冻结时的车头方向前移 fake_m 米——等价于
        "这段时间的编码器增量不算数"，同时**不动**历史累计基准，
        也不会像旧实现那样把历史偏移一起清零。

        `fake_m=None` 表示没有激光判据，按保守处理把冻结期间编码器走过的
        距离全算作假位移（与旧行为一致）。

        `yaw_fake`：冻结期间"编码器航向变化 − 陀螺积分"，也就是**假转角**
        （旋转打滑/单轮打滑时轮子差分凭空转出来的角度）。给了就从基准里扣掉，
        否则退回模式会把航向偏差原封不动留下来，解冻后建图照样歪。
        """
        raw = self._last_raw
        if raw is None:
            return False
        base = self._freeze_raw or raw
        if fake_m is None:
            fake = span_of((raw[0] - base[0], raw[1] - base[1]))
        else:
            fake = max(0.0, float(fake_m))
        changed = False
        if fake > 0.0:
            vec_raw = _rot(fake, 0.0, base[2])      # 沿冻结时车头方向的位移
            self._raw_anchor = (self._raw_anchor[0] + vec_raw[0],
                                self._raw_anchor[1] + vec_raw[1])
            self.last_jump_m = fake
            changed = True
        if yaw_fake is not None:
            # published_yaw = raw_yaw − yaw_anchor：把假转角加进锚点就等于
            # 让发布航向少转这么多，即扣掉轮子凭空转出来的角度。
            #
            # 但位置映射是 P = A_guard + R(−ψ)·(raw − A_raw)，直接改 ψ 会
            # 让整个 (raw − A_raw) 向量绕锚点旋转——锚点离车几米时，0.1 rad
            # 就能甩出半米（0.23.0 实测 0.543 m 的假跳变就是这么来的）。
            # 所以先把锚点搬到"当前位姿"上（此时 raw − A_raw = 0，旋转不产生
            # 位移），再改 ψ，发布位姿保持不动。
            p_now = self._map_pose(raw)
            self._raw_anchor = (float(raw[0]), float(raw[1]))
            if p_now is not None:
                self._guard_anchor = (float(p_now[0]), float(p_now[1]))
            self._yaw_anchor = _wrap(self._yaw_anchor + float(yaw_fake))
            self.last_jump_yaw = float(yaw_fake)
            if abs(float(yaw_fake)) > 1e-6:
                self.node.get_logger().warn(
                    '编码器里程：扣掉假转角 %.3f rad（轮子差分与陀螺之差）'
                    % float(yaw_fake))
            changed = True
        if changed:
            self.last_jump_at = time.monotonic()
            self._arm_jump_check(fake)
        return changed

    def _arm_jump_check(self, fake):
        """解冻后第一帧要自检：实际放出多少位移，是否等于"原始净位移 − 扣除"。

        恢复期车真的倒退过（例如 0.26 m）时，解冻那一帧本来就会把这段真实
        位移一起放出来——那**不是** bug。只有"实际跳变"与
        `raw_delta − fake` 对不上，才说明基准算错或重复扣了。
        """
        if self._freeze_raw is None or self._last_raw is None:
            return
        if self._last_pose is None:
            return
        d = _rot(self._last_raw[0] - self._freeze_raw[0],
                 self._last_raw[1] - self._freeze_raw[1],
                 -self._freeze_raw[2])
        self._jump_check = {
            'held': (self._last_pose.position.x, self._last_pose.position.y),
            'raw_delta': span_of(d),
            'fake': float(fake),
            'expected': float(d[0] - fake),
        }

    def _check_jump(self, gx, gy):
        """解冻首帧自检：打印 实际跳变 / 冻结期原始净位移 / 扣除，对不上才报错。"""
        chk = getattr(self, '_jump_check', None)
        if not chk:
            return
        self._jump_check = None
        held = chk['held']
        actual = math.hypot(gx - held[0], gy - held[1])
        expected = chk['expected']
        err = actual - abs(expected) if expected < 0 else actual - expected
        text = ('解冻跳变自检：实际 %.3f m ｜ 冻结期原始净位移 %.3f m ｜ 扣除 %.3f m '
                '｜ 误差 %.3f m' % (actual, chk['raw_delta'], chk['fake'], err))
        if abs(err) > float(self.p.get('jump_check_tol', 0.05)):
            self.node.get_logger().error(text + '（对不上：基准算错或重复扣除）')
        else:
            self.node.get_logger().info(text)

    def keep_current(self):
        """接受"当前原始位姿"作为新基准（放弃冻结前那个可能已错的位姿）。

        用在"重配准不可用、但必须解冻"的场合（人工搬过车、场景突变）：
        位姿会跳到按里程计推算的位置，但从此与 odom 自洽；调用方必须同时
        保持建图暂停（S3 缓冲），让这个跳变不进地图。
        """
        if self._last_raw is None:
            return False
        gx, gy, gyaw = self._map_pose(self._last_raw)
        return self.realign_to(gx, gy, gyaw)

    # ---------- 每帧 ----------

    def _on_odom(self, msg):
        out = copy.deepcopy(msg)
        raw = (out.pose.pose.position.x, out.pose.pose.position.y,
               _yaw(out.pose.pose.orientation))
        self._last_raw = raw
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
            gx, gy, gyaw = self._map_pose(raw)
            out.pose.pose.position.x = gx
            out.pose.pose.position.y = gy
            _set_yaw(out.pose.pose.orientation, gyaw)
            self._map_twist(out)
            if self._zero_twist_once:
                self._zero_twist_once = False
                out.twist.twist.linear.x = 0.0
                out.twist.twist.linear.y = 0.0
                out.twist.twist.angular.z = 0.0
            self._last_pose = copy.deepcopy(out.pose.pose)
            self._check_jump(gx, gy)
        if self._frozen:
            # 冻结时反过来：把"钉住不放"的位姿用**小协方差**送出去。
            # 协方差放大 100 倍会让 EKF 无视这条观测、继续按上一帧速度外推
            # （实测冻结 2 s 白了 0.28 m），所以这里必须收到最小。
            self._pin(out)
        elif self._inflated:
            self._inflate(out)
        self._pub.publish(out)
        self.published += 1
        self._broadcast_tf(out)

    def _broadcast_tf(self, out):
        """把刚发布的位姿广播成 odom → base_link（沿用消息自带的 stamp）。"""
        if self._tf_pub is None or self._tf_cls is None:
            return
        try:
            tf = self._tf_cls()
            tf.header.stamp = out.header.stamp
            tf.header.frame_id = out.header.frame_id or 'odom'
            tf.child_frame_id = out.child_frame_id or 'base_link'
            pose = out.pose.pose
            tf.transform.translation.x = float(pose.position.x)
            tf.transform.translation.y = float(pose.position.y)
            tf.transform.translation.z = float(pose.position.z)
            tf.transform.rotation = pose.orientation
            self._tf_pub.sendTransform(tf)
        except Exception as exc:                      # noqa: BLE001
            self.node.get_logger().warn('广播 odom→base_link 失败：%s' % exc,
                                        throttle_duration_sec=10.0)

    def _map_pose(self, raw):
        """raw → guarded 的二维刚体映射（位置与航向同一套变换）。"""
        dx = raw[0] - self._raw_anchor[0]
        dy = raw[1] - self._raw_anchor[1]
        rx, ry = _rot(dx, dy, -self._yaw_anchor)
        gx = self._guard_anchor[0] + rx
        gy = self._guard_anchor[1] + ry
        gyaw = _wrap(raw[2] - self._yaw_anchor)
        return (gx, gy, gyaw)

    def _map_twist(self, out):
        """twist 不旋转。

        nav_msgs/Odometry 的 twist 是在 `child_frame_id`（这里是 base_link 车体系）
        下表达的，不是 odom 系——位姿按 -yaw_anchor 对齐之后，d(pose)/dt 的方向
        已经自动等于车体系的前向，再转一次就会把"前进"转成"侧移/后退"，
        而 ekf.yaml 只融 vx，解冻后前向速度会缩水甚至反向。
        """
        return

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
    a = math.fmod(a + math.pi, 2.0 * math.pi)
    if a < 0:
        a += 2.0 * math.pi
    return a - math.pi


def _yaw(q):
    """四元数取偏航角（只处理平面运动）。"""
    x, y, z, w = q.x, q.y, q.z, q.w
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def _set_yaw(q, yaw):
    """只改偏航角，其余分量清零（里程计是平面位姿）。"""
    q.x = 0.0
    q.y = 0.0
    q.z = math.sin(yaw / 2.0)
    q.w = math.cos(yaw / 2.0)


def span_of(v):
    return (v[0] ** 2 + v[1] ** 2) ** 0.5
