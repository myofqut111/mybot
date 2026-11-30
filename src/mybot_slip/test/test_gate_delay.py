# -*- coding: utf-8 -*-
"""延迟门控：被判为异常的窗口时间段里的帧必须丢掉。"""
import os
import sys
import types
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))

from mybot_slip.slip_node import SlipNode


def is_bad(intervals, t, pad=0.05):
    """借 SlipNode 的同名方法做判断（只用到 _bad_intervals）。"""
    stub = types.SimpleNamespace(_bad_intervals=list(intervals))
    return SlipNode._frame_is_bad(stub, t, pad)


class FrameIsBadTest(unittest.TestCase):
    def test_inside_window(self):
        self.assertTrue(is_bad([(10.0, 10.4)], 10.2))

    def test_pad_extends_window(self):
        self.assertTrue(is_bad([(10.0, 10.4)], 9.97))    # 起点前 3 cm
        self.assertTrue(is_bad([(10.0, 10.4)], 10.43))

    def test_outside_window_kept(self):
        self.assertFalse(is_bad([(10.0, 10.4)], 9.80))
        self.assertFalse(is_bad([(10.0, 10.4)], 10.60))

    def test_multiple_windows(self):
        ivs = [(5.0, 5.4), (9.0, 9.4)]
        self.assertTrue(is_bad(ivs, 9.2))
        self.assertFalse(is_bad(ivs, 7.0))


if __name__ == '__main__':
    unittest.main()
