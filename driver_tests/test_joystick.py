"""Desktop integration tests without Tk, ROS or network."""
import unittest
from types import SimpleNamespace
from kuka_driver.joystick import JoystickSimulation

class JoystickTests(unittest.TestCase):
    def test_existing_motor_frame_drives_new_chassis(self):
        lab = JoystickSimulation()
        active = SimpleNamespace(v=.2, w=0., state="active")
        for _ in range(10):
            lab.advance(active, .05)
        self.assertAlmostEqual(lab.pose[0], .1)
        self.assertEqual(lab.pose[1:], (0.,0.))
        idle = SimpleNamespace(v=.2, w=.5, state="idle")
        pose = lab.pose
        self.assertEqual(lab.advance(idle, .05), pose)
        self.assertFalse(lab.driver.armed)

    def test_rotation_reset_and_long_gap(self):
        lab = JoystickSimulation()
        frame = SimpleNamespace(v=0., w=.7, state="active")
        lab.advance(frame, .05)
        self.assertAlmostEqual(lab.pose[2], .035)
        pose = lab.pose
        self.assertEqual(lab.advance(frame, 1.), pose)
        lab.reset()
        self.assertEqual(lab.pose, (0.,0.,0.))

    def test_long_running_storage_is_bounded(self):
        lab = JoystickSimulation()
        frame = SimpleNamespace(v=.2, w=.7, state="active")
        for _ in range(300):
            lab.advance(frame, .05)
        self.assertLessEqual(len(lab.chassis.history), 200)

    def test_simulated_lift_hold_release_reset(self):
        lab = JoystickSimulation()
        for _ in range(10):
            lab.advance_lift(True,False,.1)
        self.assertAlmostEqual(lab.lift_fraction,.25)
        self.assertAlmostEqual(lab.advance_lift(False,False,.1),.25)
        self.assertAlmostEqual(lab.advance_lift(True,True,.1),.25)
        self.assertAlmostEqual(lab.advance_lift(False,True,.1),.225)
        self.assertAlmostEqual(lab.advance_lift(True,False,2),.225)
        for _ in range(100):
            lab.advance_lift(True,False,.1)
        self.assertEqual(lab.lift_fraction,1.)
        for _ in range(100):
            lab.advance_lift(False,True,.1)
        self.assertEqual(lab.lift_fraction,0.)
        lab.advance_lift(True,False,.1)
        lab.reset()
        self.assertEqual(lab.lift_fraction,0.)
