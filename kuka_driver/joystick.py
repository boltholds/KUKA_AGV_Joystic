"""Adapter from the desktop motor simulation to the new driver core."""
from math import isfinite
from .core import KukaDriver, RobotStatus, BatteryStatus, SimulatedChassis

# Deliberately synthetic; never derived from actual robot telemetry.
_SIM_READY = RobotStatus(2, True, True, True, False, False, False,
                         False, False, True, 0, 0)
_SIM_BATTERY = BatteryStatus(0, 0, 100.0, 0)

class JoystickSimulation:
    def __init__(self, max_v=0.3, max_w=0.8):
        if not all(isfinite(x) and x > 0 for x in (max_v, max_w)):
            raise ValueError("Invalid simulation limits")
        self.max_v, self.max_w = max_v, max_w
        self.reset()

    def reset(self):
        self._time = 0.0
        self.lift_fraction = 0.0  # synthetic 0..1, not physical travel
        self.chassis = SimulatedChassis()
        self.driver = KukaDriver(self.chassis, clock=lambda: self._time)
        # Match existing desktop simulation scale; not hardware values.
        self.driver.max_linear = self.max_v
        self.driver.max_angular = self.max_w
        self.driver.update_status(_SIM_READY)
        self.driver.update_battery(_SIM_BATTERY)

    @property
    def pose(self):
        return self.chassis.x, self.chassis.y, self.chassis.yaw

    def stop(self):
        self.driver.stop("desktop input released")

    def advance_lift(self, up, down, dt):
        """Local model only; never accesses ROS, a transport or the real robot."""
        if not isfinite(dt) or not 0 <= dt <= .1:
            return self.lift_fraction
        direction = int(bool(up))-int(bool(down))
        self.lift_fraction = min(1., max(0., self.lift_fraction + direction*.25*dt))
        return self.lift_fraction

    def advance(self, frame, dt):
        """Integrate the already-ramped LOCAL motor frame for one GUI interval."""
        if not isfinite(dt) or dt < 0 or dt > 0.1 + 1e-9:
            self.stop()
            return self.pose
        if frame.state != "active":
            self.stop()
            self._time += dt
            return self.pose
        if dt == 0:
            return self.pose
        self.driver.update_status(_SIM_READY)
        self.driver.update_battery(_SIM_BATTERY)
        # One bounded frame; rearm is explicit and applies only to simulation.
        if not self.driver.armed:
            self.driver.arm()
        try:
            self.driver.command(frame.v, frame.w, max(0.001, dt))
        except (ValueError, RuntimeError):
            self.stop()
            return self.pose
        self._time += dt
        self.driver.tick()
        return self.pose
