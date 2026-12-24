"""Deterministic tests of the isolated simulated motor command path."""
import time
import unittest
from motor_controller import MotorController, SimulationWorker


class MotorControllerTests(unittest.TestCase):
    def setUp(self):
        self.now = 10.0
        self.motor = MotorController(clock=lambda: self.now)

    def advance(self, seconds):
        self.now += seconds
        self.motor.tick()
        return self.motor.snapshot()[-1]

    def test_deadman_and_release(self):
        self.motor.submit(.3, .8, False)
        self.assertEqual(self.advance(.05).v, 0)
        self.motor.submit(.3, .8, True)
        self.assertGreater(self.advance(.05).v, 0)
        self.motor.submit(.3, .8, False)
        frame = self.motor.snapshot()[-1]
        self.assertEqual((frame.v, frame.w), (0, 0))

    def test_clamp_and_acceleration(self):
        self.motor.submit(9, -9, True)
        frame = self.advance(.05)
        self.assertAlmostEqual(frame.target_v, .3)
        self.assertAlmostEqual(frame.target_w, -.8)
        self.assertAlmostEqual(frame.v, .02)
        self.assertAlmostEqual(frame.w, -.06)
        for _ in range(20):
            self.motor.submit(9, -9, True)
            frame = self.advance(.05)
        self.assertAlmostEqual(frame.v, .3)
        self.assertAlmostEqual(frame.w, -.8)

    def test_adjustable_simulation_ramp(self):
        self.motor.configure_ramp(.2,.6)
        self.motor.submit(.3,.8,True)
        frame=self.advance(.05)
        self.assertAlmostEqual(frame.v,.01)
        self.assertAlmostEqual(frame.w,.03)
        with self.assertRaises(ValueError):
            self.motor.configure_ramp(float('nan'),.5)
        self.assertEqual((self.motor.acceleration,self.motor.angular_acceleration),(.2,.6))

    def test_watchdog_requires_release(self):
        self.motor.submit(.3, .8, True)
        self.advance(.05)
        frame = self.advance(.3)
        self.assertEqual((frame.v, frame.w), (0, 0))
        self.assertIn("watchdog", frame.state)
        self.motor.submit(.3, .8, True)
        self.assertEqual(self.advance(.05).v, 0)
        self.motor.submit(0, 0, False)
        self.motor.submit(.3, 0, True)
        self.assertGreater(self.advance(.05).v, 0)

    def test_delayed_input_cannot_hide_timeout(self):
        self.motor.submit(.3, 0, True)
        self.advance(.05)
        self.now += 1
        self.motor.submit(.3, 0, True)
        self.assertEqual(self.advance(.05).v, 0)
        self.assertIn("watchdog", self.motor.snapshot()[-1].state)

    def test_invalid_input_and_stop(self):
        self.motor.submit(float("nan"), 0, True)
        self.assertIn("invalid", self.motor.snapshot()[-1].state)
        self.motor.submit(.3, .4, True)
        self.assertEqual(self.advance(.05).v, 0)
        self.motor.submit(0, 0, False)
        self.motor.submit(.3, 0, True)
        self.advance(.05)
        self.motor.stop("focus lost")
        self.assertEqual(self.motor.snapshot()[-1].v, 0)

    def test_log_is_bounded_and_close_is_final(self):
        for _ in range(300):
            self.advance(.05)
        self.assertEqual(len(self.motor.snapshot()), 200)
        self.motor.close()
        frame = self.motor.snapshot()[-1]
        self.motor.submit(.3, .8, True)
        self.advance(.05)
        self.assertEqual(self.motor.snapshot()[-1], frame)
        self.assertEqual(frame.state, "closed")

    def test_worker_watchdog_without_ui_ticks(self):
        controller = MotorController(timeout=.15)
        worker = SimulationWorker(controller)
        worker.start()
        try:
            controller.submit(.3, .8, True)
            deadline = time.monotonic() + 2.0
            while time.monotonic() < deadline:
                if "watchdog" in controller.snapshot()[-1].state:
                    break
                time.sleep(.01)
            frame = controller.snapshot()[-1]
            self.assertIn("watchdog", frame.state)
            self.assertEqual((frame.v, frame.w), (0, 0))
        finally:
            worker.close()
        self.assertEqual(controller.snapshot()[-1].state, "closed")
