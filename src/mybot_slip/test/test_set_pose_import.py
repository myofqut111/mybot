"""回归：_call_set_pose 第二次调用不能炸 UnboundLocalError。

原因：`from robot_localization.srv import SetPose` 原本写在
`if self._set_pose_cli is None:` 里面。第一次调用建好 client（服务不在时
只警告返回），第二次跳过 if，`SetPose` 这个局部名从没绑定 → 抛
`local variable 'SetPose' referenced before assignment`，位姿校正就丢了。
"""
import os
import unittest

_SRC = os.path.join(
    os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
    'mybot_slip', 'slip_node.py')


class SetPoseImportTest(unittest.TestCase):

    def test_import_outside_client_lazy_init(self):
        with open(_SRC, encoding='utf-8') as fh:
            src = fh.read()
        body = src.split('def _call_set_pose(', 1)[1].split('\n    def ', 1)[0]
        self.assertIn('from robot_localization.srv import SetPose', body)
        import_at = body.index('from robot_localization.srv import SetPose')
        if_at = body.index('if self._set_pose_cli is None:')
        self.assertLess(import_at, if_at,
                        'SetPose 必须在 if self._set_pose_cli is None 之前导入')


if __name__ == '__main__':
    unittest.main()
