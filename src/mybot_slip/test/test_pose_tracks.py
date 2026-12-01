"""`_pose_tracks` / `_unfreeze_stale` 的回归：位姿对象按字段取，别当下标。"""
import math
from types import SimpleNamespace

import pytest

from mybot_slip.slip_node import SlipNode


def _quat(yaw):
    return SimpleNamespace(x=0.0, y=0.0, z=math.sin(yaw / 2.0), w=math.cos(yaw / 2.0))


def _pose(x, y, yaw):
    return SimpleNamespace(position=SimpleNamespace(x=x, y=y, z=0.0),
                           orientation=_quat(yaw))


class _Stub(object):
    """只提供 `_pose_tracks` 需要的属性（不启动 ROS 节点）。"""

    def __init__(self, pose, guarded, now=10.0):
        self._pose = pose
        self._pose_t = now
        self._track_gate = True
        self._now = lambda: now
        self.odom_guard = SimpleNamespace(_last_pose=guarded)
        self.logs = []

    def get_logger(self):
        return SimpleNamespace(info=lambda t: self.logs.append(t),
                               warn=lambda t: self.logs.append(t))


def test_pose_tracks_accepts_pose_object():
    """守卫的 _last_pose 是 Pose —— 以前 gp[0] 会抛 TypeError。"""
    stub = _Stub((1.0, 2.0, 0.3), _pose(1.02, 2.01, 0.31))
    assert SlipNode._pose_tracks(stub, dist_m=0.12, dyaw_rad=0.20, span_s=1.0) is True
    assert stub._track_gate is False          # 追上就自动解除
    assert any('已跟上新基准' in t for t in stub.logs)


def test_pose_tracks_rejects_big_gap():
    stub = _Stub((1.0, 2.0, 0.3), _pose(2.0, 2.0, 0.3))
    assert SlipNode._pose_tracks(stub) is False
    assert stub._track_gate is True


def test_unfreeze_stale_arms_track_gate():
    """参考帧过期路径没有 /set_pose，必须让写图等 EKF 追上。"""
    calls = {}

    class _Guard(object):
        def set_frozen(self, want, fake):
            calls['set_frozen'] = (want, fake)

        def keep_current(self):
            calls['keep_current'] = True

    class _Trusted(object):
        def note_release(self):
            calls['note_release'] = True

    stub = SimpleNamespace(odom_guard=_Guard(), trusted=_Trusted(),
                           _track_gate=False,
                           _clear_costmaps=lambda quiet=True: calls.setdefault('clear', True),
                           get_logger=lambda: SimpleNamespace(warn=lambda t: None))
    SlipNode._unfreeze_stale(stub)
    assert stub._track_gate is True
    assert calls['set_frozen'] == (False, 0.0)
    assert calls['keep_current'] is True
    assert calls['note_release'] is True
