# -*- coding: utf-8 -*-
"""《补充说明》§3/§4/§5.2：可信运动状态与恢复准入。"""
import os
import sys
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))

from mybot_slip import trusted as T


def v(slip=True, vtype='LINEAR_SLIP'):
    return {'slip': slip, 'type': vtype if slip else None, 'ratios': {},
            'reasons': [], 'detail': {}}


class TrustedTest(unittest.TestCase):
    def test_normal_is_s0(self):
        t = T.TrustedState()
        st, _ = t.update(v(False), machine_state='normal')
        self.assertEqual(st, T.S0)
        self.assertTrue(t.map_allowed)
        self.assertTrue(t.nav_allowed)
        self.assertIsNone(t.speed_cap)

    def test_suspect_is_s1_and_limits_speed(self):
        t = T.TrustedState()
        st, _ = t.update(v(), machine_state='slip')
        self.assertEqual(st, T.S1)
        self.assertFalse(t.map_allowed)   # 暂停持久地图写入
        self.assertTrue(t.nav_allowed)    # 但还没禁止导航
        self.assertEqual(t.speed_cap, (0.10, 0.50))

    def test_s1_needs_two_clean_windows_to_exit(self):
        t = T.TrustedState()
        t.update(v(), machine_state='slip')
        st, _ = t.update(v(False), machine_state='normal')
        self.assertEqual(st, T.S1)             # 一个干净窗不够（滞回）
        st, _ = t.update(v(False), machine_state='normal')
        self.assertEqual(st, T.S0)

    def test_confirmed_is_s2(self):
        t = T.TrustedState()
        st, _ = t.update(v(), machine_state='recovery', confirmed=True)
        self.assertEqual(st, T.S2)
        # S2 位姿已冻结：写进去的就是脏图，所以建图要停
        self.assertFalse(t.map_allowed)
        self.assertFalse(t.nav_allowed)

    def test_sensor_conflict_escalates_s3_then_s4(self):
        t = T.TrustedState()
        t.update(v(vtype='SENSOR_CONFLICT'), machine_state='slip')
        st, reason = t.update(v(vtype='SENSOR_CONFLICT'), machine_state='slip')
        self.assertEqual(st, T.S3)
        self.assertIn('冲突', reason)
        self.assertFalse(t.nav_allowed)
        t.update(v(vtype='SENSOR_CONFLICT'), machine_state='slip')
        st, _ = t.update(v(vtype='SENSOR_CONFLICT'), machine_state='slip')
        self.assertEqual(st, T.S4)
        self.assertFalse(t.nav_allowed)
        self.assertFalse(t.map_allowed)

    def test_no_independent_observation_is_s4(self):
        t = T.TrustedState()
        st, reason = t.update(v(), machine_state='slip', scan_ok=False)
        self.assertEqual(st, T.S4)
        self.assertIn('独立位移观测', reason)

    def test_pose_jump_enters_s3_until_relocalized(self):
        t = T.TrustedState()
        t.note_pose_jump(0.20)
        st, reason = t.update(v(False), machine_state='normal')
        self.assertEqual(st, T.S3)
        self.assertIn('位姿跳变', reason)
        t.note_relocalized()
        for _ in range(2):
            st, _ = t.update(v(False), machine_state='normal')
        self.assertEqual(st, T.S0)


class AdmissionTest(unittest.TestCase):
    def base(self, **kw):
        args = dict(state=T.S2, scan_ok=True, imu_ok=True, tilt_deg=0.0,
                    consecutive_fail=0, max_fail=2, max_tilt_deg=10.0)
        args.update(kw)
        return T.check_admission(v(), **args)

    def test_pass_when_everything_ok(self):
        ok, why = self.base()
        self.assertTrue(ok, why)

    def test_reject_without_type(self):
        ok, why = T.check_admission(v(False), state=T.S2, scan_ok=True, imu_ok=True)
        self.assertFalse(ok)
        self.assertIn('类型不可信', why)

    def test_reject_in_s3_s4(self):
        self.assertFalse(self.base(state=T.S3)[0])
        self.assertFalse(self.base(state=T.S4)[0])

    def test_reject_without_scan(self):
        ok, why = self.base(scan_ok=False)
        self.assertFalse(ok)
        self.assertIn('独立位移观测', why)

    def test_reject_when_imu_down(self):
        self.assertFalse(self.base(imu_ok=False)[0])

    def test_reject_when_tilted(self):
        ok, why = self.base(tilt_deg=12.0)
        self.assertFalse(ok)
        self.assertIn('倾斜', why)

    def test_reject_after_two_failures(self):
        ok, why = self.base(consecutive_fail=2)
        self.assertFalse(ok)
        self.assertIn('连续失败', why)


if __name__ == '__main__':
    unittest.main()


class MapPauseReasonTest(unittest.TestCase):
    """v2 §1：门控只看可信状态，每个状态都要给出"为什么停写图"。"""

    def setUp(self):
        self.t = T.TrustedState()

    def _go(self, verdict, **kw):
        self.t.update(verdict, **kw)

    def test_s0_no_reason(self):
        self._go({'slip': False, 'type': None})
        self.assertEqual(self.t.state, T.S0)
        self.assertEqual(self.t.map_pause_reason, '')
        self.assertTrue(self.t.map_allowed)

    def test_s1_blocks_mapping(self):
        self._go({'slip': True, 'type': 'LINEAR_SLIP', 'ratios': {'linear': 0.9}})
        self.assertEqual(self.t.state, T.S1)
        self.assertFalse(self.t.map_allowed)
        self.assertIn('候选异常', self.t.map_pause_reason)

    def test_s2_reason_mentions_frozen(self):
        self._go({'slip': True, 'type': 'LINEAR_SLIP', 'ratios': {'linear': 0.9}},
                 confirmed=True)
        self.assertEqual(self.t.state, T.S2)
        self.assertIn('冻结', self.t.map_pause_reason)

    def test_s4_reason(self):
        for _ in range(int(T.DEFAULTS['conflict_windows_s4'])):
            self._go({'slip': True, 'type': 'SENSOR_CONFLICT'})
        self.assertEqual(self.t.state, T.S4)
        self.assertIn('不可判定', self.t.map_pause_reason)


class HoldAfterReleaseTest(unittest.TestCase):
    """解冻后先锁 S3，攒够干净窗才回 S0（《补充说明》§7/§8）。"""

    def setUp(self):
        from mybot_slip import trusted
        self.m = trusted.TrustedState({'hold_clean_windows': 2})
        self.clean = {'slip': False, 'type': None}

    def test_release_holds_s3(self):
        self.m.note_release()
        st, why = self.m.update(self.clean, pose_ok=True)
        self.assertEqual(st, 'S3')
        self.assertIn('解冻缓冲', why)
        self.assertFalse(self.m.map_allowed)

    def test_two_clean_windows_release(self):
        self.m.note_release()
        self.m.update(self.clean, pose_ok=True)
        st, why = self.m.update(self.clean, pose_ok=True)
        self.assertEqual(st, 'S0')
        self.assertIn('复检通过', why)
        self.assertTrue(self.m.map_allowed)

    def test_bad_pose_restarts_count(self):
        self.m.note_release()
        self.m.update(self.clean, pose_ok=True)
        st, _ = self.m.update(self.clean, pose_ok=False)
        self.assertEqual(st, 'S3')
        st, _ = self.m.update(self.clean, pose_ok=True)
        self.assertEqual(st, 'S3')      # 计数被重置，还要再攒够 2 窗

    def test_slip_during_hold_stays_abnormal(self):
        self.m.note_release()
        bad = {'slip': True, 'type': 'LINEAR_SLIP'}
        st, _ = self.m.update(bad, pose_ok=True)
        self.assertIn(st, ('S1', 'S2'))


class S4TimeoutTest(unittest.TestCase):
    """0.26.2：S4 超时回到 S3 复检，且冷静期内不再立刻判回 S4。"""

    def test_s4_timeout_goes_to_s3(self):
        t = T.TrustedState()
        st, _ = t.update(v(), machine_state='slip', scan_ok=False)
        self.assertEqual(st, T.S4)
        t.note_s4_timeout()
        self.assertEqual(t.state, T.S3)
        self.assertTrue(t.holding)
        self.assertFalse(t.map_allowed)
        self.assertFalse(t.nav_allowed)

    def test_allow_s4_false_does_not_reenter(self):
        t = T.TrustedState()
        t.update(v(), machine_state='slip', scan_ok=False)
        t.note_s4_timeout()
        # 冷静期内：即使激光仍不可用、仍在打滑，也不能再判 S4
        st, _ = t.update(v(), machine_state='slip', scan_ok=False, allow_s4=False)
        self.assertNotEqual(st, T.S4)
