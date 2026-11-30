# -*- coding: utf-8 -*-
"""多初值重配准：初值偏了 0.12 rad 也要能拉回真值。"""
import math
import os
import sys
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))

from mybot_slip import refit

ROOM = 2.0


def raycast(x, y, phi=0.0, n=240, rmax=8.0):
    lo, hi = -math.pi, math.pi
    inc = (hi - lo) / n
    out = []
    for i in range(n):
        th = lo + i * inc + phi          # 传感器朝向直接烘进采样方向
        c, s = math.cos(th), math.sin(th)
        best = rmax
        for plane in (ROOM, -ROOM):
            if abs(c) > 1e-9:
                t = (plane - x) / c
                if t > 0 and -ROOM <= y + t * s <= ROOM:
                    best = min(best, t)
            if abs(s) > 1e-9:
                t = (plane - y) / s
                if t > 0 and -ROOM <= x + t * c <= ROOM:
                    best = min(best, t)
        out.append(best)
    return {'ranges': out, 'angle_min': lo, 'angle_increment': inc,
            'range_max': rmax}


class BestFitTest(unittest.TestCase):
    def test_recovers_rotation_with_biased_init(self):
        ref = raycast(0.0, 0.0, 0.0)
        cur = raycast(0.1, 0.0, 0.30)        # 真值：转 0.30 rad、前进 0.1 m
        fit, used = refit.best_fit(ref, cur, yaw0=0.18, spread=0.15,
                                   params={'min_quality': 0.0})
        self.assertIsNotNone(fit)
        self.assertTrue(fit.get('ok'))
        self.assertLess(abs(float(fit['dtheta']) - 0.30), 0.08)
        # 旋转越大、重叠越少，质量分会掉；这里只要求"可用于判断"
        self.assertGreater(float(fit.get('quality') or 0.0), 0.35)

    def test_spread_zero_uses_given_init(self):
        ref = raycast(0.0, 0.0, 0.0)
        cur = raycast(0.0, 0.0, 0.10)
        _fit, used = refit.best_fit(ref, cur, yaw0=0.10, spread=0.0,
                                    params={'min_quality': 0.0})
        self.assertAlmostEqual(used, 0.10)

    def test_picks_higher_quality_candidate(self):
        ref = raycast(0.0, 0.0, 0.0)
        cur = raycast(0.0, 0.0, 0.0)         # 完全静止，任何初值都该给高质量
        fit, _ = refit.best_fit(ref, cur, yaw0=0.15, spread=0.15,
                                params={'min_quality': 0.0})
        self.assertTrue(fit.get('ok'))
        self.assertLess(abs(float(fit['dtheta'])), 0.05)


if __name__ == '__main__':
    unittest.main()
