#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""会动的假机器人（认 /cmd_vel 的版本）。

- 订阅 /cmd_vel，按指令积分"世界位姿"；里程计按"指令速度"积分
  （打滑窗口里世界不动、里程计照涨 = 轮子空转）。
- 10 Hz 发 /scan（4x3 m 房间 raycast）、20 Hz 发 /odom、/imu。
- 20 Hz 往 /cmd_vel_nav 发 0.15 m/s，冒充 nav2 一直在下发。
- 环境变量 SLIP_FROM / SLIP_TO：这段时间里世界冻结（打滑）。

用法：
  SLIP_FROM=5 SLIP_TO=10 python3 mock_bot.py
"""
import math
import os
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import Imu, LaserScan
from tf2_ros import TransformBroadcaster
from geometry_msgs.msg import TransformStamped


class MockBot(Node):
    def __init__(self):
        super().__init__('mock_bot')
        self.odom_pub = self.create_publisher(Odometry, '/odom', 20)
        self.filt_pub = self.create_publisher(Odometry, '/odometry/filtered', 20)
        self.sm_pub = self.create_publisher(Odometry, '/scan_match/odom', 20)
        self.scan_pub = self.create_publisher(LaserScan, '/scan', 10)
        self.imu_pub = self.create_publisher(Imu, '/imu', 20)
        self.nav_pub = self.create_publisher(Twist, '/cmd_vel_nav', 20)
        self.tfb = TransformBroadcaster(self)
        self.create_subscription(Twist, '/cmd_vel', self._on_cmd, 20)

        self.cmd = (0.0, 0.0)
        self.cmd_at = 0.0

        # 世界位姿（真实）与里程计位姿（轮子算的）
        self.wx = 0.0
        self.wy = 0.0
        self.wyaw = 0.0
        self.ox = 0.0
        self.oy = 0.0
        self.oyaw = 0.0

        self.t0 = time.monotonic()
        self.last = self.t0
        self.n = 0
        self.create_timer(0.1, self._tick)      # 10 Hz：scan + odom
        self.create_timer(0.05, self._nav)      # 20 Hz：冒充导航

        self.slip_from = float(os.environ.get('SLIP_FROM', '0') or 0)
        self.slip_to = float(os.environ.get('SLIP_TO', '0') or 0)
        self.slip_ratio = float(os.environ.get('SLIP_RATIO', '0') or 0)

    # ---- 假导航：一直要 0.15 m/s 直行 ----
    def _nav(self):
        tw = Twist()
        tw.linear.x = 0.15
        self.nav_pub.publish(tw)

    def _on_cmd(self, msg):
        self.cmd = (msg.linear.x, msg.angular.z)
        self.cmd_at = time.monotonic()

    def _ray(self, x, y, yaw, a):
        dx, dy = math.cos(a), math.sin(a)
        best = 8.0
        if dx > 1e-6:
            best = min(best, (2.0 - x) / dx)
        elif dx < -1e-6:
            best = min(best, (-2.0 - x) / dx)
        if dy > 1e-6:
            best = min(best, (1.5 - y) / dy)
        elif dy < -1e-6:
            best = min(best, (-1.5 - y) / dy)
        return max(0.05, best)

    def _tick(self):
        now = time.monotonic()
        dt = max(1e-3, now - self.last)
        self.last = now

        v, w = self.cmd
        if now - self.cmd_at > 0.5:        # 没有遥控时按"导航一直要 0.15"走
            v, w = 0.15, 0.0

        # 里程计：按轮子转的角度算（不管有没有真的动）
        self.ox += v * dt * math.cos(self.oyaw)
        self.oy += v * dt * math.sin(self.oyaw)
        self.oyaw += w * dt

        # 世界：打滑窗口里按 SLIP_RATIO 打折（0=完全空转，0.5=半滑）
        t = now - self.t0
        slipping = self.slip_from and self.slip_from <= t < (self.slip_to or 1e9)
        k = self.slip_ratio if slipping else 1.0
        if k > 0.0:
            self.wx += k * v * dt * math.cos(self.wyaw)
            self.wy += k * v * dt * math.sin(self.wyaw)
            self.wyaw += k * w * dt

        stamp = self.get_clock().now().to_msg()

        # ---- scan（世界位姿）----
        sc = LaserScan()
        sc.header.stamp = stamp
        sc.header.frame_id = 'laser_link'
        sc.angle_min = -math.pi
        sc.angle_max = math.pi
        sc.range_max = 8.0
        n = 240
        sc.ranges = [self._ray(self.wx, self.wy, self.wyaw, -math.pi + (i + 0.5) * 2 * math.pi / n)
                     for i in range(n)]
        sc.angle_increment = 2 * math.pi / n
        self.scan_pub.publish(sc)

        # ---- odom（轮子位姿）----
        od = Odometry()
        od.header.stamp = stamp
        od.header.frame_id = 'odom'
        od.child_frame_id = 'base_link'
        od.pose.pose.position.x = self.ox
        od.pose.pose.position.y = self.oy
        od.pose.pose.orientation.z = math.sin(self.oyaw / 2.0)
        od.pose.pose.orientation.w = math.cos(self.oyaw / 2.0)
        od.twist.twist.linear.x = v
        od.twist.twist.angular.z = w
        self.odom_pub.publish(od)

        # ---- 激光匹配速度（真机由 scan_match_odom 发；这里用"世界速度"当真相）----
        sm = Odometry()
        sm.header.stamp = stamp
        sm.header.frame_id = 'odom'
        sm.child_frame_id = 'base_link'
        sm.twist.twist.linear.x = k * v
        sm.twist.twist.angular.z = k * w
        sm.twist.covariance[0] = 0.0004
        sm.twist.covariance[7] = 0.01
        sm.twist.covariance[35] = 0.0004
        self.sm_pub.publish(sm)

        # ---- 假的融合位姿（模拟 EKF 输出）：让"等第一帧融合位姿"这道门能过 ----
        fp = Odometry()
        fp.header.stamp = stamp
        fp.header.frame_id = 'map'
        fp.child_frame_id = 'base_link'
        fp.pose.pose.position.x = self.ox
        fp.pose.pose.position.y = self.oy
        fp.pose.pose.orientation.z = math.sin(self.oyaw / 2.0)
        fp.pose.pose.orientation.w = math.cos(self.oyaw / 2.0)
        self.filt_pub.publish(fp)

        # ---- imu ----
        im = Imu()
        im.header.stamp = stamp
        im.angular_velocity.z = w
        im.linear_acceleration.z = 9.81
        self.imu_pub.publish(im)

        tf = TransformStamped()
        tf.header.stamp = stamp
        tf.header.frame_id = 'odom'
        tf.child_frame_id = 'base_link'
        tf.transform.translation.x = self.ox
        tf.transform.translation.y = self.oy
        tf.transform.rotation.z = math.sin(self.oyaw / 2.0)
        tf.transform.rotation.w = math.cos(self.oyaw / 2.0)
        self.tfb.sendTransform(tf)
        self.n += 1


def main():
    rclpy.init()
    n = MockBot()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
