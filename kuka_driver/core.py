"""Bounded command lifecycle for a simulated chassis; no hardware publishing."""
from collections import deque
from dataclasses import dataclass
from math import cos, sin, isfinite
from typing import Optional, Tuple
import time

class DriverNotReady(RuntimeError):
    pass

@dataclass(frozen=True)
class RobotStatus:
    mode: int
    amr_ready: bool
    amr_readytomove: bool
    motor_enabled: bool
    amr_pause: bool
    emergency_on: bool
    sleeping: bool
    amr_lowpower: bool
    amr_offlinestate: bool
    battery48v_on: bool
    error_code: int
    error_type: int

@dataclass(frozen=True)
class BatteryStatus:
    charge_status: int
    charge_station_status: int
    percentage: float
    error_code: int

@dataclass(frozen=True)
class Motion:
    linear: float = 0.0
    angular: float = 0.0

STOP = Motion()

class SimulatedChassis:
    """Unicycle approximation, not an actual KUKA controller model."""
    def __init__(self):
        self.x = self.y = self.yaw = 0.0
        self.command = STOP
        self.history = deque(maxlen=200)

    def advance(self, command: Motion, dt: float):
        self.command = command
        w = command.angular
        v = command.linear
        if abs(w) < 1e-12:
            self.x += v * cos(self.yaw) * dt
            self.y += v * sin(self.yaw) * dt
        else:
            end = self.yaw + w * dt
            self.x += v / w * (sin(end) - sin(self.yaw))
            self.y += v / w * (cos(self.yaw) - cos(end))
            self.yaw = end
        self.history.append((command, dt))

class KukaDriver:
    """Single-threaded simulation core. Caller steps tick() on a fixed schedule."""
    def __init__(self, chassis: SimulatedChassis, clock=time.monotonic):
        if type(chassis) is not SimulatedChassis:
            raise TypeError("v0.1 accepts only SimulatedChassis")
        self.chassis = chassis
        self.clock = clock
        self.status: Optional[RobotStatus] = None
        self.battery: Optional[BatteryStatus] = None
        self.status_at = self.battery_at = float("-inf")
        self.armed = False
        self.motion = STOP
        self.until = float("-inf")
        self.last_tick = self.clock()
        self.last_reason = "disarmed"
        # Limits are illustrative simulation settings, not KUKA safety values.
        self.status_timeout = 0.5
        self.battery_timeout = 6.0
        self.max_tick_gap = 0.25
        self.max_linear = 0.2
        self.max_angular = 0.3
        self.max_duration = 1.0

    def update_status(self, status: RobotStatus):
        self.status = status
        self.status_at = self.clock()
        self._stop_if_blocked()

    def update_battery(self, battery: BatteryStatus):
        self.battery = battery
        self.battery_at = self.clock()
        self._stop_if_blocked()

    def blockers(self) -> Tuple[str, ...]:
        reasons = []
        now = self.clock()
        s, b = self.status, self.battery
        if s is None or now - self.status_at > self.status_timeout:
            reasons.append("status_missing_or_stale")
        if s is not None:
            # Conservative software checks, not a reconstruction of certified interlocks.
            checks = (
                (s.mode != 2, "manual_mode_2_required_for_sim_demo"),
                (not s.amr_ready, "not_ready"),
                (not s.amr_readytomove, "not_ready_to_move"),
                (not s.motor_enabled, "motors_disabled"),
                (s.amr_pause, "paused"),
                (s.emergency_on, "emergency_reported"),
                (s.sleeping, "sleeping"),
                (s.amr_lowpower, "low_power"),
                (s.amr_offlinestate, "offline"),
                (not s.battery48v_on, "power_not_reported_on"),
                (s.error_code != 0 or s.error_type != 0, "controller_error"),
            )
            reasons.extend(reason for blocked, reason in checks if blocked)
        if b is None or now - self.battery_at > self.battery_timeout:
            reasons.append("battery_missing_or_stale")
        if b is not None:
            if b.charge_status != 0 or b.charge_station_status != 0:
                reasons.append("charging_or_unknown_charge_state")
            if b.error_code != 0:
                reasons.append("battery_error")
            if not isfinite(b.percentage) or not 0 < b.percentage <= 100:
                reasons.append("invalid_battery_percentage")
        return tuple(reasons)

    def _stop_if_blocked(self):
        if self.armed:
            reasons = self.blockers()
            if reasons:
                self.stop(", ".join(reasons))

    def arm(self):
        reasons = self.blockers()
        if reasons:
            self.stop(", ".join(reasons))
            raise DriverNotReady(self.last_reason)
        self.stop("explicit_rearm")
        self.armed = True
        self.last_tick = self.clock()
        self.last_reason = "armed_simulation"

    def move(self, linear: float, duration: float):
        self.command(linear, 0.0, duration)

    def rotate(self, angular: float, duration: float):
        self.command(0.0, angular, duration)

    def command(self, linear: float, angular: float, duration: float):
        # Validate before changing any simulated target; reject by disarming.
        if (not all(isfinite(x) for x in (linear, angular, duration)) or
            abs(linear) > self.max_linear or abs(angular) > self.max_angular or
            not 0 < duration <= self.max_duration):
            self.stop("invalid_command")
            raise ValueError(self.last_reason)
        self._stop_if_blocked()
        if not self.armed:
            raise DriverNotReady(self.last_reason)
        # Flush prior interval before installing a new command.
        self.tick()
        if not self.armed:
            raise DriverNotReady(self.last_reason)
        self.motion = Motion(linear, angular)
        self.until = self.clock() + duration

    def stop(self, reason="user_stop"):
        self.motion = STOP
        self.until = float("-inf")
        self.armed = False
        self.last_reason = reason
        self.chassis.advance(STOP, 0.0)

    def tick(self):
        now = self.clock()
        elapsed = now - self.last_tick
        start = self.last_tick
        self.last_tick = now
        if not isfinite(elapsed) or elapsed < 0 or elapsed > self.max_tick_gap:
            self.stop("scheduler_gap")
            return
        self._stop_if_blocked()
        if not self.armed:
            return
        active = max(0.0, min(now, self.until) - start)
        if active > 0:
            self.chassis.advance(self.motion, active)
        if now >= self.until and self.motion != STOP:
            self.stop("command_expired")
