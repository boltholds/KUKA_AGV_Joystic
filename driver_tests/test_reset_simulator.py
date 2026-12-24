import unittest
from reset_simulator import SCENARIOS, Outcome, simulate


class ResetSimulatorTests(unittest.TestCase):
    def test_all_scenarios(self):
        expected = (
            Outcome.REPORTED_CLEAR, Outcome.STILL_ACTIVE, Outcome.REJECTED,
            Outcome.TIMEOUT, Outcome.UNVERIFIED, Outcome.BLOCKED, Outcome.UNVERIFIED,
        )
        self.assertEqual(len(SCENARIOS), len(expected))
        for scenario, outcome in zip(SCENARIOS, expected):
            with self.subTest(scenario=scenario.title):
                result = simulate(scenario)
                self.assertEqual(result.outcome, outcome)
                self.assertIn("НЕТ ПОДКЛЮЧЕНИЯ К РОБОТУ", result.report())
                self.assertIn("Разрешение движения не выдаётся", result.report())

    def test_blocked_has_no_request(self):
        result = simulate(SCENARIOS[5])
        self.assertEqual(result.outcome, Outcome.BLOCKED)
        self.assertNotIn("Создан локальный учебный запрос", result.report())

    def test_acknowledgement_is_not_clear(self):
        for i in [1, 4, 6]:
            result = simulate(SCENARIOS[i])
            self.assertNotEqual(result.outcome, Outcome.REPORTED_CLEAR)

    def test_repeat_is_deterministic(self):
        self.assertEqual(simulate(SCENARIOS[0]), simulate(SCENARIOS[0]))


if __name__ == "__main__":
    unittest.main()
