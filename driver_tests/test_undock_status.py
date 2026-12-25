import unittest
from undock_status import snapshot


class UndockObservationTests(unittest.TestCase):
    def sample(self, contact=1, station=1, charge=0, voltage=51):
        return {"status": ({"cs_isconnection": contact}, 99.9),
                "battery": ({"charge_station_status": station,
                             "charge_status": charge, "voltage": voltage}, 98.)}

    def test_docked_not_charging(self):
        state, details = snapshot(self.sample(), 100., True)
        self.assertIn("соединение", state)
        self.assertIn("сам по себе", state)
        self.assertIn("48–50 В", state)
        self.assertIn("cs_isconnection: 1", details)

    def test_no_contact_not_permission(self):
        state, _ = snapshot(self.sample(0, 0, voltage=49), 100., True)
        self.assertIn("не допуск", state)

    def test_mismatch(self):
        state, _ = snapshot(self.sample(1, 0), 100., True)
        self.assertIn("расходятся", state)

    def test_stale_or_disconnected(self):
        for now, connected in ((101., True), (100., False)):
            state, details = snapshot(self.sample(), now, connected)
            self.assertIn("не подтверждён", state)
            self.assertIn("cs_isconnection: —", details)

    def test_unknown_flag(self):
        state, _ = snapshot(self.sample(2), 100., True)
        self.assertIn("не подтверждён", state)


if __name__ == "__main__":
    unittest.main()
