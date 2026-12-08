import tempfile
import unittest
from pathlib import Path

from inspection.job_diagnostics import failure_text, planning_failure


class JobDiagnosticsTests(unittest.TestCase):
    def test_missing_positions_reports_stage_and_recovery(self):
        with tempfile.TemporaryDirectory() as tmp:
            folder=Path(tmp)
            (folder/'progress.json').write_text('{"stage":"核对采集坐标"}',encoding='utf-8')
            result=planning_failure(KeyError('positions'),folder,False)
            self.assertEqual(result['technical_error'],"KeyError('positions')")
            text=failure_text(result,folder)
            self.assertIn('核对采集坐标未通过',text)
            self.assertIn('缺少对应的实测关节位置',text)
            self.assertIn('再冻结和框选',text)
            self.assertNotIn('positions',text)
            self.assertIn('未发送运动命令',text)

    def test_collision_message_is_kept_and_motion_attempt_is_reported(self):
        error='起点碰撞检查未通过：base_link ↔ inspection_visible_0。检查台沿。'
        with tempfile.TemporaryDirectory() as tmp:
            folder=Path(tmp)
            result=planning_failure(ValueError(error),folder,True)
            text=failure_text(result,folder)
            self.assertIn(error,text)
            self.assertIn('已尝试发送运动命令',text)

    def test_unknown_structure_failure_keeps_technical_context_off_display(self):
        with tempfile.TemporaryDirectory() as tmp:
            folder=Path(tmp)
            result=planning_failure(KeyError('unexpected_field'),folder,False)
            self.assertIn('unexpected_field',result['technical_error'])
            self.assertIn('数据格式异常',failure_text(result,folder))
            self.assertNotIn('unexpected_field',failure_text(result,folder))
