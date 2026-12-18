import unittest
from dataclasses import replace
from math import nan, inf
from kuka_driver.core import KukaDriver, RobotStatus, BatteryStatus, SimulatedChassis, STOP, DriverNotReady

class DriverTests(unittest.TestCase):
    def setUp(self):
        self.now = 0.0
        self.chassis = SimulatedChassis()
        self.d = KukaDriver(self.chassis, lambda: self.now)
        self.s = RobotStatus(2, True, True, True, False, False, False, False, False, True, 0, 0)
        self.b = BatteryStatus(0, 0, 70.0, 0)
        self.d.update_status(self.s)
        self.d.update_battery(self.b)

    def step(self, dt, refresh=True):
        self.now += dt
        if refresh:
            self.d.update_status(self.s)
        self.d.tick()

    def test_move_expires(self):
        self.d.arm()
        self.d.move(0.1, 0.2)
        for _ in range(5): self.step(0.05)
        self.assertAlmostEqual(self.chassis.x, 0.02)
        self.assertEqual(self.chassis.command, STOP)
        self.assertFalse(self.d.armed)

    def test_rotate(self):
        self.d.arm()
        self.d.rotate(0.2, 0.2)
        for _ in range(5): self.step(0.05)
        self.assertAlmostEqual(self.chassis.yaw, 0.04)
        self.assertAlmostEqual(self.chassis.x, 0)

    def test_no_status(self):
        d = KukaDriver(SimulatedChassis(), lambda: self.now)
        with self.assertRaises(DriverNotReady): d.arm()

    def test_ready_flags(self):
        for field, value in (("mode", 0), ("amr_ready", False), ("amr_readytomove", False),
                             ("motor_enabled", False), ("amr_pause", True), ("emergency_on", True),
                             ("sleeping", True), ("amr_lowpower", True), ("amr_offlinestate", True),
                             ("battery48v_on", False), ("error_code", 775), ("error_type", 2130464)):
            with self.subTest(field=field):
                self.d.update_status(replace(self.s, **{field: value}))
                with self.assertRaises(DriverNotReady): self.d.arm()

    def test_charging_blocks(self):
        for b in (replace(self.b, charge_status=1), replace(self.b, charge_station_status=1),
                  replace(self.b, error_code=1), replace(self.b, percentage=nan)):
            self.d.update_battery(b)
            with self.assertRaises(DriverNotReady): self.d.arm()

    def test_stale_status_disarms(self):
        self.d.arm()
        self.d.move(0.1, 1)
        for _ in range(7): self.step(0.1, False)
        self.assertFalse(self.d.armed)
        self.assertEqual(self.chassis.command, STOP)
        self.assertIn("stale", self.d.last_reason)

    def test_stale_battery(self):
        self.now = 7
        self.d.update_status(self.s)
        with self.assertRaises(DriverNotReady): self.d.arm()

    def test_emergency_latches(self):
        self.d.arm()
        self.d.move(0.1, 0.5)
        self.d.update_status(replace(self.s, emergency_on=True))
        self.assertFalse(self.d.armed)
        self.d.update_status(self.s)
        with self.assertRaises(DriverNotReady): self.d.move(0.1, 0.5)

    def test_scheduler_gap(self):
        self.d.arm()
        self.d.move(0.1, 0.5)
        self.step(0.3)
        self.assertEqual(self.chassis.command, STOP)
        self.assertEqual(self.d.last_reason, "scheduler_gap")

    def test_invalid_values_disarm(self):
        for v,w,t in ((nan,0,1),(0,inf,1),(0.5,0,1),(0,0,-1),(0,0,2)):
            self.d.arm()
            with self.assertRaises(ValueError): self.d.command(v,w,t)
            self.assertFalse(self.d.armed)

    def test_stop(self):
        self.d.arm()
        self.d.move(0.1, 0.5)
        self.step(0.1)
        self.d.stop()
        x = self.chassis.x
        self.step(0.1)
        self.assertEqual(x, self.chassis.x)
        self.assertEqual(self.chassis.command, STOP)

    def test_reject_other_chassis(self):
        with self.assertRaises(TypeError): KukaDriver(object())

if __name__ == "__main__":
    unittest.main()
