# -*- coding: utf-8 -*-
"""状态机：确认、分流、后退校验、放大膨胀、放弃。"""
import os
import sys
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))

from mybot_slip import state as st


def verdict(t=None, denc=0.05):
    return {'slip': t is not None, 'type': t, 'ratios': {'primary': 1.0}, '_denc': denc}


class NormalTest(unittest.TestCase):
    def test_clean_stays_normal(self):
        m = st.SlipStateMachine()
        for i in range(5):
            out = m.step(i * 0.3, verdict())
            self.assertIsNone(out['action'])
        self.assertEqual(m.state, st.NORMAL)

    def test_single_window_does_not_trigger(self):
        m = st.SlipStateMachine({'confirm_window_s': 0.0})
        out = m.step(0.0, verdict('LINEAR_SLIP'))
        self.assertIsNone(out['action'])
        self.assertEqual(m.state, st.SLIP)


class ConfirmTest(unittest.TestCase):
    def test_two_windows_confirm_back(self):
        m = st.SlipStateMachine({'confirm_window_s': 0.0})
        m.step(0.0, verdict('LINEAR_SLIP', denc=0.06))
        out = m.step(0.3, verdict('LINEAR_SLIP', denc=0.06))
        self.assertEqual(out['action'], 'back')
        # 表 9-1 / §9.3：后退固定 0.12 m、速度 0.15 m/s、超时 1.5 s
        self.assertAlmostEqual(out['distance'], 0.12)
        self.assertAlmostEqual(out['speed'], 0.15)
        self.assertAlmostEqual(out['timeout_s'], 1.5)
        self.assertAlmostEqual(out['rear_check_m'], 0.30)

    def test_confirmation_needs_time(self):
        m = st.SlipStateMachine({'confirm_windows': 2, 'confirm_window_s': 1.0})
        m.step(0.0, verdict('LINEAR_SLIP'))
        out = m.step(0.3, verdict('LINEAR_SLIP'))     # 只有 0.3 s
        self.assertIsNone(out['action'])
        out = m.step(1.2, verdict('LINEAR_SLIP'))
        self.assertEqual(out['action'], 'back')

    def test_second_back_is_longer(self):
        """§9.5：第二次恢复后退 0.20 m。0.25.0 起失败就结束本轮，
        所以这里改成"同一轮里第一次后退 0.12 m；失败后回 NORMAL"。"""
        m = st.SlipStateMachine({'confirm_window_s': 0.0})
        m.step(0.0, verdict('LINEAR_SLIP', denc=2.0))
        first = m.step(0.3, verdict('LINEAR_SLIP', denc=2.0))
        self.assertAlmostEqual(first['distance'], 0.12)
        m.on_action_done(0.6, ok=False)
        self.assertIsNone(m.pending_action)
        self.assertEqual(m.state, st.NORMAL)

    def test_drop_back_to_normal(self):
        m = st.SlipStateMachine({'confirm_window_s': 0.0})
        m.step(0.0, verdict('LINEAR_SLIP'))
        # 0.23.2：第一个空窗会被容忍（B 方案），第二个干净窗才退回 NORMAL
        m.step(0.3, verdict())
        self.assertEqual(m.state, st.SLIP)
        m.step(0.6, verdict())
        self.assertEqual(m.state, st.NORMAL)


class StallTest(unittest.TestCase):
    def test_stall_escapes_without_backing(self):
        """方案 §3：堵转不后退、不加力，停车上报等人工。"""
        m = st.SlipStateMachine({'confirm_window_s': 0.0})
        m.step(0.0, verdict('STALL'))
        # 方案 §12 Tstall：必须持续 0.6 s
        out = m.step(0.8, verdict('STALL'))
        self.assertEqual(out['action'], 'stop')
        self.assertTrue(out.get('terminal'))
        self.assertNotIn('distance', out)
        self.assertEqual(m.stats['backs'], 0)
        # 停车做完就收工等人工，不再重试
        done = m.on_action_done(2.0, ok=True, moved=0.0)
        self.assertEqual(done['action'], 'abort')
        self.assertEqual(m.state, st.FAILED)


class RecoveryTest(unittest.TestCase):
    def _to_recovery(self):
        m = st.SlipStateMachine({'confirm_window_s': 0.0})
        m.step(0.0, verdict('LINEAR_SLIP', denc=0.06))
        out = m.step(0.3, verdict('LINEAR_SLIP', denc=0.06))
        self.assertEqual(out['action'], 'back')
        return m

    def test_action_done_enters_check(self):
        m = self._to_recovery()
        out = m.on_action_done(0.6, ok=True, moved=0.10)
        # 方案 §3：后退完成后接一次低速重试，而不是直接宣布恢复
        self.assertEqual(out['action'], 'go')
        self.assertEqual(m.state, st.RECOVERY)

    def test_short_back_escalates(self):
        m = self._to_recovery()
        out = m.on_action_done(0.6, ok=True, moved=0.01)   # 只退到期望的 20%
        # 方案 §7：最多两次，第二次仍是同类型动作（不发明新姿势）
        self.assertEqual(out['action'], 'back')
        self.assertIn('第 2 次', out['reason'])
        self.assertEqual(m.state, st.RECOVERY)

    def test_repeat_failures_do_not_abort(self):
        """0.25.0：动作失败按"结束本轮"处理，不再累积到 FAILED，也不排 inflate。"""
        m = self._to_recovery()
        out = m.on_action_done(0.6, ok=False, moved=0.0)
        self.assertEqual(out['action'], 'stop')
        self.assertEqual(m.state, st.NORMAL)
        # 已经回 NORMAL，再收到回执只是空转，不会再排动作
        for t in (1.2, 1.8, 2.4):
            self.assertIsNone(m.on_action_done(t, ok=False, moved=0.0)['action'])
        self.assertNotEqual(m.state, st.FAILED)

    def test_clean_windows_recover(self):
        m = self._to_recovery()
        m.on_action_done(0.6, ok=True, moved=0.12)      # 后退完成 → 低速重试
        m.on_action_done(1.2, ok=True, moved=0.10)      # 重试完成 → CHECK
        # §9.5：静止 0.3 s 后先采两个干净窗（这里第一次只算第 1 个）
        self.assertIsNone(m.step(2.0, verdict())['action'])
        probe = m.step(2.4, verdict())
        self.assertEqual(probe['action'], 'probe')
        self.assertAlmostEqual(probe['distance'], 0.05)
        # 探针走完 → 复检一次（1 个干净窗）就恢复
        m.on_action_done(2.8, ok=True, moved=0.05)
        out = m.step(3.2, verdict())
        self.assertEqual(out['action'], 'recovered')
        self.assertEqual(m.state, st.NORMAL)
        self.assertEqual(m.recoveries, 0)

    def test_slip_during_check_goes_back_to_recovery(self):
        m = self._to_recovery()
        m.on_action_done(0.6, ok=True, moved=0.12)
        m.on_action_done(1.2, ok=True, moved=0.10)
        m.step(2.0, verdict())          # 第 1 个干净窗
        m.step(2.4, verdict())          # 第 2 个干净窗 → 发出 probe
        m.on_action_done(2.8, ok=True, moved=0.05)
        m.step(3.5, verdict('LINEAR_SLIP'))
        self.assertEqual(m.state, st.SLIP)

    def test_max_recovery_aborts(self):
        """0.25.0：失败不再走到 FAILED；上限只管"次数统计"，本轮一律结束。"""
        m = st.SlipStateMachine({'confirm_window_s': 0.0, 'max_recovery': 2})
        m.step(0.0, verdict('LINEAR_SLIP'))
        m.step(0.3, verdict('LINEAR_SLIP'))
        actions = []
        for i in range(3):
            out = m.on_action_done(1.0 + i, ok=False)
            actions.append(out['action'])
        self.assertNotIn('abort', actions)
        self.assertEqual(m.state, st.NORMAL)

    def test_snapshot_fields(self):
        m = st.SlipStateMachine()
        snap = m.snapshot()
        for k in ('state', 'type', 'recoveries', 'stats'):
            self.assertIn(k, snap)


class NoExecutorTest(unittest.TestCase):
    """执行器不在时的行为：不卡死、别装死。"""

    def _confirm(self, m, t0=0.0, n=3):
        for i in range(n):
            m.step(t0 + i * 0.6, verdict('LINEAR_SLIP'))

    def test_recovery_disabled_stays_in_slip(self):
        m = st.SlipStateMachine({'confirm_window_s': 0.0})
        m.allow_recovery = False
        self._confirm(m)
        self.assertEqual(m.state, st.SLIP)
        self.assertIsNone(m.pending_action)

    def test_action_timeout_does_not_hang(self):
        m = st.SlipStateMachine({'confirm_window_s': 0.0, 'action_timeout_s': 2.0})
        self._confirm(m)
        self.assertEqual(m.state, st.RECOVERY)
        out = m.step(10.0, verdict('LINEAR_SLIP'))
        self.assertEqual(out['action'], 'none')
        self.assertEqual(m.state, st.CHECK)
        self.assertEqual(m.stats['timeouts'], 1)

    def test_action_before_timeout_waits(self):
        m = st.SlipStateMachine({'confirm_window_s': 0.0, 'action_timeout_s': 20.0})
        self._confirm(m)
        out = m.step(1.4, verdict('LINEAR_SLIP'))
        self.assertIsNone(out['action'])
        self.assertEqual(m.state, st.RECOVERY)

    def test_failed_back_ends_round(self):
        """0.25.0：后退失败 → 停车并结束本轮（回 NORMAL），不再换姿势重试。"""
        m = st.SlipStateMachine({'confirm_window_s': 0.0})
        m.step(0.0, verdict('LINEAR_SLIP'))
        out = m.step(0.3, verdict('LINEAR_SLIP'))
        self.assertEqual(out['action'], 'back')
        out = m.on_action_done(1.0, ok=False, moved=0.0)
        self.assertEqual(out['action'], 'stop')
        self.assertEqual(m.state, st.NORMAL)
        self.assertIsNone(m.pending_action)

    def test_failed_escape_ends_round(self):
        """旋转卡死也一样：失败就结束本轮，不连续硬转。"""
        m = st.SlipStateMachine({'confirm_window_s': 0.0})
        m.step(0.0, verdict('ANGULAR_SLIP'))
        m.step(0.3, verdict('ANGULAR_SLIP'))
        self.assertEqual(m.pending_action['action'], 'escape')
        out = m.on_action_done(1.0, ok=False, moved=0.0)
        self.assertEqual(out['action'], 'stop')
        self.assertEqual(m.state, st.NORMAL)

    def test_stall_keeps_escaping(self):
        """堵转：任何情况下都不发后退，只停车上报。"""
        m = st.SlipStateMachine({'confirm_window_s': 0.0})
        m.step(0.0, verdict('STALL'))
        # 方案 §12 Tstall：堵转要持续 0.6 s，0.4 s 时还不该动
        out = m.step(0.4, verdict('STALL'))
        self.assertIsNone(out['action'])
        out = m.step(0.8, verdict('STALL'))
        self.assertEqual(out['action'], 'stop')
        self.assertEqual(m.stats['backs'], 0)
        self.assertEqual(m.stats['escapes'], 0)

    def _fail_by_stall(self, m, t=0.0):
        """0.25.0 起失败不再进 FAILED，只剩"堵转"这类 terminal 类型能走到 FAILED。"""
        m.step(t, verdict('STALL'))
        m.step(t + 0.7, verdict('STALL'))
        return m.on_action_done(t + 1.2, ok=True, moved=0.0)

    def test_failed_state_resets_after_cooldown(self):
        m = st.SlipStateMachine({'confirm_window_s': 0.0, 'max_recovery': 2,
                                 'recovery_cooldown_s': 5.0,
                                 'auto_reset_failed': True})
        self._fail_by_stall(m)
        self.assertEqual(m.state, st.FAILED)
        out = m.step(30.0, verdict())
        self.assertEqual(out['action'], 'reset')
        self.assertEqual(m.state, st.NORMAL)

    def test_failed_needs_upper_reset_by_default(self):
        """人工 reset 路径（auto_reset_failed=False 时）"""
        m = st.SlipStateMachine({'confirm_window_s': 0.0, 'max_recovery': 2,
                                 'recovery_cooldown_s': 5.0,
                                 'auto_reset_failed': False})
        self._fail_by_stall(m)
        self.assertEqual(m.state, st.FAILED)
        out = m.step(30.0, verdict())
        self.assertEqual(out.get('action'), None)
        self.assertEqual(m.state, st.FAILED)
        self.assertTrue(m.request_reset(30.0))
        out = m.step(31.0, verdict())          # 只过了 1 s，不够静止 2 s
        self.assertEqual(m.state, st.FAILED)
        out = m.step(32.1, verdict())
        self.assertEqual(out['action'], 'reset')
        self.assertEqual(m.state, st.NORMAL)


if __name__ == '__main__':
    unittest.main()


class ConfirmGapTest(unittest.TestCase):
    """0.23.2（B 方案）：确认期允许夹 1 个"停着/抖一下"的空窗。"""

    def _m(self):
        return st.SlipStateMachine({'confirm_window_s': 0.0})

    def _clean(self, move=0.0):
        v = verdict()
        v['move_m'] = move
        return v

    def test_one_gap_then_confirm(self):
        m = self._m()
        m.step(0.0, verdict('LINEAR_SLIP', denc=0.06))
        out = m.step(0.4, self._clean(0.0))
        self.assertEqual(m.state, st.SLIP)
        self.assertIn('容忍空窗', out['reason'])
        out = m.step(0.8, verdict('LINEAR_SLIP', denc=0.06))
        self.assertEqual(out['action'], 'back')

    def test_two_gaps_drop(self):
        m = self._m()
        m.step(0.0, verdict('LINEAR_SLIP', denc=0.06))
        m.step(0.4, self._clean(0.0))
        out = m.step(0.8, self._clean(0.0))
        self.assertEqual(m.state, st.NORMAL)
        self.assertEqual(out['reason'], 'dropped')

    def test_gap_too_long_drop(self):
        m = self._m()
        m.step(0.0, verdict('LINEAR_SLIP', denc=0.06))
        out = m.step(2.0, self._clean(0.0))   # 超过 confirm_gap_s 1.5 s
        self.assertEqual(m.state, st.NORMAL)
        self.assertEqual(out['reason'], 'dropped')

    def test_clean_forward_window_drop(self):
        m = self._m()
        m.step(0.0, verdict('LINEAR_SLIP', denc=0.06))
        out = m.step(0.4, self._clean(0.25))  # 车明显在往前走
        self.assertEqual(m.state, st.NORMAL)
        self.assertEqual(out['reason'], 'dropped')


class WarmupKeepsStateTest(unittest.TestCase):
    """0.23.3：warmup/无效窗不能把恢复链路推成 failed。"""

    def _bad(self):
        return {'slip': False, 'type': None, 'usable': False,
                'reasons': ['warmup'], 'ratios': {}, 'detail': {}, 'move_m': 0.0}

    def test_check_survives_warmup(self):
        m = st.SlipStateMachine({'confirm_window_s': 0.0})
        m.step(0.0, verdict('LINEAR_SLIP', denc=0.06))
        m.step(0.3, verdict('LINEAR_SLIP', denc=0.06))   # → recovery
        # 动作没人执行，超时后进 CHECK
        m.step(10.0, verdict())
        for i in range(6):
            m.step(10.4 + i * 0.4, self._bad())
        self.assertNotEqual(m.state, st.FAILED)

    def test_slip_survives_warmup(self):
        m = st.SlipStateMachine({'confirm_window_s': 0.0})
        m.step(0.0, verdict('LINEAR_SLIP', denc=0.06))
        out = m.step(0.4, self._bad())
        self.assertEqual(m.state, st.SLIP)
        self.assertEqual(m.slip_count, 1)          # 计数没有被无效窗重置
        self.assertIn('窗口不可用', out['reason'])


class ReleaseAfterFailTest(unittest.TestCase):
    """0.25.0：动作失败立刻结束本轮（不再卸力重试），避免冻结期继续累加里程计。"""

    def test_fail_ends_round(self):
        m = st.SlipStateMachine({'confirm_window_s': 0.0})
        m.step(0.0, verdict('LINEAR_SLIP', denc=0.06))
        m.step(0.3, verdict('LINEAR_SLIP', denc=0.06))     # → recovery，派 back
        out = m.on_action_done(2.0, ok=False, moved=0.06)
        self.assertEqual(out['action'], 'stop')
        self.assertIn('本轮结束', out['reason'])
        self.assertEqual(m.state, st.NORMAL)
        self.assertIsNone(m.pending_action)
        self.assertIsNone(m.step(2.2, verdict())['action'])


class StuckWindowsEscapeTest(unittest.TestCase):
    """0.23.5：窗口一直无效不能把状态锁死（实测 /cmd_vel 全 0 → 覆盖率 0%）。"""

    def _bad(self):
        return {'slip': False, 'type': None, 'usable': False,
                'reasons': ['指令覆盖 0%'], 'ratios': {}, 'detail': {}, 'move_m': 0.0}

    def test_release_after_stuck_max(self):
        m = st.SlipStateMachine({'confirm_window_s': 0.0, 'stuck_max_s': 3.0})
        m.step(0.0, verdict('LINEAR_SLIP', denc=0.06))
        m.step(0.3, verdict('LINEAR_SLIP', denc=0.06))     # → recovery
        hit = None
        for i in range(10):
            out = m.step(0.6 + i * 0.4, self._bad())
            if out.get('action') == 'stop':
                hit = out
                break
        self.assertEqual(m.state, st.NORMAL)
        self.assertIsNotNone(hit)
        self.assertIn('放弃本轮', hit['reason'])


class ProbePendingInCheckTest(unittest.TestCase):
    """CHECK 期发出 probe 后，在探针未回执前不能提前宣布 recovered。"""

    def test_clean_window_during_probe_waits_for_report(self):
        m = st.SlipStateMachine({'confirm_window_s': 0.0, 'action_timeout_s': 4.0})
        m.step(0.0, verdict('LINEAR_SLIP', denc=0.06))
        m.step(0.3, verdict('LINEAR_SLIP', denc=0.06))
        m.on_action_done(0.6, ok=True, moved=0.12)   # back -> slow_go
        m.on_action_done(1.0, ok=True, moved=0.10)   # go -> CHECK
        m.step(2.0, verdict())                       # 第 1 个干净窗
        probe = m.step(2.4, verdict())               # 第 2 个干净窗 -> probe
        self.assertEqual(probe['action'], 'probe')
        self.assertIsNotNone(m.pending_action)

        # probe 还在执行时再来一个干净窗，不能提前恢复成 NORMAL
        mid = m.step(2.8, verdict())
        self.assertIsNone(mid['action'])
        self.assertEqual(m.state, st.CHECK)
        self.assertIn('probing', mid['reason'])

        # 收到 probe 回执并通过 settle + 复检窗后才恢复 NORMAL
        m.on_action_done(3.0, ok=True, moved=0.05)
        out = m.step(3.5, verdict())
        self.assertEqual(out['action'], 'recovered')
        self.assertEqual(m.state, st.NORMAL)

    def test_probe_timeout_in_check_unblocks_recovery(self):
        m = st.SlipStateMachine({'confirm_window_s': 0.0, 'action_timeout_s': 2.0})
        m.step(0.0, verdict('LINEAR_SLIP', denc=0.06))
        m.step(0.3, verdict('LINEAR_SLIP', denc=0.06))
        m.on_action_done(0.6, ok=True, moved=0.12)
        m.on_action_done(1.0, ok=True, moved=0.10)
        m.step(2.0, verdict())
        probe = m.step(2.4, verdict())
        self.assertEqual(probe['action'], 'probe')
        self.assertEqual(m.action_deadline, 6.4)
        # 回执丢失并在 action_deadline 之后再来干净窗，应清理挂起探针并继续恢复
        out = m.step(7.0, verdict())
        self.assertIsNone(m.pending_action)
        self.assertEqual(out['action'], 'recovered')
        self.assertEqual(m.state, st.NORMAL)
