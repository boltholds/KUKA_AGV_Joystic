import unittest
from datetime import datetime, timezone
from robot_errors import (ErrorHistory, status_rows, base_rows, app_rows,
                          diagnostic_report, vda_age, vda_rows, code_text)


class ErrorTests(unittest.TestCase):
    def test_raw_error_even_if_processed_zero(self):
        rows = status_rows({"raw_error_code": 34320, "error_code": 0, "error_type": 1024,
                            "localizer_normal": False})
        self.assertEqual(len(rows), 3)
        self.assertIn("0x8610", rows[0].code)
        self.assertIn("VSLAM", rows[0].description)
        self.assertEqual(rows[0].level, "2")

    def test_unknown_not_guessed(self):
        row, = status_rows({"raw_error_code": 12345})
        self.assertIn("Неизвестный", row.description)
        self.assertEqual(code_text(True), "нет данных")
        self.assertEqual(status_rows({}), [])

    def test_source_separation(self):
        self.assertNotIn("VSLAM", base_rows({"error_code": 34320})[0].description)
        self.assertEqual(len(app_rows({"error_code": [0, 34320, 34320, {}]})), 1)
        self.assertEqual(vda_rows({"errors": [{"errorLevel":"WARNING","errorType":"other","errorDescription":"Original"}]})[0].level, "Предупреждение")

    def test_slam_pose_diagnostic_not_controller_exception(self):
        pose, camera = app_rows({"error_code": [0x8201, 0x8610]})
        self.assertIn("Недостоверная локализация SLAM", pose.description)
        self.assertIn("preflight не изменены", pose.description)
        self.assertEqual(pose.level, "1")
        self.assertIn("камеры Visual SLAM", camera.description)
        self.assertNotIn("Офлайн-планирование", camera.description)
        self.assertIn("не расшифрован", status_rows({"error_type": 1024})[0].level)

    def test_history_transient(self):
        h = ErrorHistory()
        for value in (34320,34320,0,34320):
            h.observe({"raw_error_code": value}, 10)
        self.assertEqual(len(h.entries), 2)
        h.reset()
        self.assertEqual(len(h.entries),0)

    def test_missing_and_stale(self):
        wall = datetime.now(timezone.utc)
        report = diagnostic_report({"status": ({"raw_error_code":34320},1)}, {}, 10, wall)
        self.assertIn("устарели", report[0][0])
        self.assertIn("нет данных", report[1][0])
        self.assertFalse(vda_age({"timestamp":wall.isoformat()}, True, 9, 10, wall)[1])
        self.assertFalse(vda_age({}, False, 9, 10, wall)[1])
