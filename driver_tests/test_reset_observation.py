import unittest

from robot_errors import ErrorHistory, ResetObservation


class ResetObservationTests(unittest.TestCase):
    def test_records_transitions_in_window(self):
        monitor = ResetObservation()
        data = {"rst_on": False, "raw_error_code": 515}
        monitor.start((data, 99.5), 100)
        monitor.observe(data, 99.9)
        monitor.observe(data, 100.1)
        monitor.observe({"rst_on": True, "raw_error_code": 515}, 100.2)
        monitor.observe({"rst_on": False, "raw_error_code": 0}, 100.3)
        monitor.observe(data, 131)
        self.assertEqual(monitor.samples, 3)
        self.assertTrue(monitor.reset_seen)
        self.assertEqual(len(monitor.events), 3)
        self.assertIn("0x0203", monitor.report(102))
        self.assertIn("не подтверждают", monitor.report(131))

    def test_stale_baseline_and_no_data(self):
        monitor = ResetObservation()
        monitor.start(({"rst_on": True}, 90), 100)
        self.assertIsNone(monitor.baseline)
        self.assertIn("результат сброса неизвестен", monitor.report(131))

    def test_disconnect_clears_observation(self):
        history = ErrorHistory()
        history.reset_observation.start(None, 100)
        history.observe({"rst_on": True}, 101)
        self.assertTrue(history.reset_observation.reset_seen)
        history.reset()
        self.assertIsNone(history.reset_observation.started)

    def test_duplicate_and_old_samples(self):
        monitor = ResetObservation()
        monitor.start(None, 100)
        monitor.observe({"rst_on": False}, 101)
        monitor.observe({"rst_on": True}, 101)
        monitor.observe({"rst_on": True}, 100.5)
        self.assertEqual(monitor.samples, 1)
        self.assertFalse(monitor.reset_seen)


if __name__ == "__main__":
    unittest.main()
