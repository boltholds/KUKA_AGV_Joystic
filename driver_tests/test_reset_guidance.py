import unittest

from robot_errors import ResetObservation, reset_guidance, status_rows


def state(raw=0, processed=0, kind=0):
    return {"raw_error_code": raw, "error_code": processed, "error_type": kind,
            "rst_on": False, "touch_edge_on": 0, "localizer_normal": False}


class ResetGuidanceTests(unittest.TestCase):
    def test_bumper_and_estop_require_hardware(self):
        for code in (0x202, 0x203, 0x204, 0x307):
            with self.subTest(code=code):
                guide = reset_guidance(ResetObservation.snapshot(state(code, 0xB07, 1)))
                self.assertIn("аппаратного Reset", guide)

    def test_known_suite_procedure(self):
        guide = reset_guidance(ResetObservation.snapshot(state(0xB07, 0xB07, 1)))
        self.assertIn("Clear Errors", guide)
        self.assertIn("DebugMode", guide)

    def test_unknown_does_not_recommend_software(self):
        for sample in (state(0x8610), state(0xB07, 0x8610), state(kind=1024)):
            self.assertIn("не подтверждено", reset_guidance(ResetObservation.snapshot(sample)))

    def test_bumper_is_named(self):
        self.assertIn("задний бампер", status_rows(state(515))[0].description)

    def test_reset_outcome_tracks_sustained_zero(self):
        monitor = ResetObservation()
        monitor.start((state(515, 515, 1068), 99), 100)
        monitor.observe(state(515), 101)
        self.assertIn("сохраняются", monitor.outcome(101))
        monitor.observe(state(), 102)
        self.assertIn("ожидается", monitor.outcome(102))
        for t in (103, 104, 105):
            monitor.observe(state(), t)
        self.assertIn("не менее 3 с", monitor.outcome(105))
        monitor.observe(state(kind=1024), 106)
        self.assertIn("сохраняются", monitor.outcome(106))
        self.assertIn("неизвестен", monitor.outcome(109))

    def test_gaps_and_missing_fields(self):
        monitor = ResetObservation()
        monitor.start((state(515), 99), 100)
        monitor.observe(state(), 101)
        monitor.observe(state(), 105)
        self.assertIn("ожидается", monitor.outcome(105))
        monitor.observe({"raw_error_code": 0}, 106)
        self.assertIn("неполный", monitor.outcome(106))

    def test_completed_window_preserves_observed_result(self):
        monitor = ResetObservation()
        monitor.start((state(515), 99), 100)
        for t in (125, 126, 127, 128, 129, 130):
            monitor.observe(state(), t)
        self.assertIn("не менее 3 с", monitor.outcome(160))
        self.assertIn("не подтверждают", monitor.report(160))

    def test_no_baseline_fault_not_reported_clear(self):
        monitor = ResetObservation()
        monitor.start((state(), 99), 100)
        monitor.observe(state(), 101)
        self.assertIn("не подтверждён", monitor.outcome(101))


if __name__ == "__main__":
    unittest.main()
