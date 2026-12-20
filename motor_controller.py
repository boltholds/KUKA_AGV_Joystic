"""Isolated joystick command model. No network, ROS, device or hardware access."""
from collections import deque
from dataclasses import dataclass
import math
import threading
import time


@dataclass(frozen=True)
class SimCommand:
    sequence: int
    time: float
    target_v: float
    target_w: float
    v: float
    w: float
    state: str


class SimulatedPublisher:
    """An in-process test sink, not a ROS publisher."""
    def __init__(self, capacity=200):
        self._history = deque(maxlen=capacity)

    def publish(self, frame):
        self._history.append(frame)

    def snapshot(self):
        return tuple(self._history)


def _clamp(value, limit):
    return min(limit, max(-limit, value))


def _approach(current, target, delta):
    return current + _clamp(target - current, delta)


class MotorController:
    """Simulation-only limits, input deadman and input-heartbeat watchdog."""
    period = 0.05

    def __init__(self, *, max_v=0.30, max_w=0.80, acceleration=0.40,
                 angular_acceleration=1.20, timeout=0.25, clock=time.monotonic):
        values = (max_v, max_w, acceleration, angular_acceleration, timeout)
        if not all(math.isfinite(x) and x > 0 for x in values):
            raise ValueError("Simulation limits must be positive finite values")
        self.max_v, self.max_w = max_v, max_w
        self.acceleration, self.angular_acceleration = acceleration, angular_acceleration
        self.timeout = timeout
        self._clock = clock
        self._lock = threading.RLock()
        self._sink = SimulatedPublisher()
        self._sequence = 0
        self._last_tick = self._clock()
        self._last_input = None
        self._target_v = self._target_w = self._v = self._w = 0.0
        self._state = "idle"
        self._blocked = False
        self._active = False
        self._closed = False
        self._emit(self._last_tick)

    def configure_ramp(self, acceleration, angular_acceleration):
        """Set local simulation ramp atomically, never a hardware parameter."""
        if not all(math.isfinite(x) and x > 0 for x in (acceleration, angular_acceleration)):
            raise ValueError("Simulation ramp must be positive and finite")
        with self._lock:
            if self._closed:
                return
            self.acceleration, self.angular_acceleration = acceleration, angular_acceleration

    def _emit(self, now):
        self._sequence += 1
        self._sink.publish(SimCommand(
            self._sequence, now, self._target_v, self._target_w,
            self._v, self._w, self._state))

    def _stop(self, reason, now, block):
        self._active = False
        self._blocked = block
        self._target_v = self._target_w = self._v = self._w = 0.0
        self._state = reason
        self._last_tick = now
        self._emit(now)

    def _expire(self, now):
        if self._active and self._last_input is not None and now - self._last_input >= self.timeout:
            self._stop("watchdog: release deadman", now, True)

    def submit(self, v, w, deadman):
        """Refresh local GUI input. Values are simulated m/s and rad/s."""
        with self._lock:
            if self._closed:
                return
            now = self._clock()
            self._expire(now)
            if not deadman:
                if self._active or self._blocked or self._state != "idle":
                    self._stop("idle", now, False)
                self._last_input = None
                return
            if self._blocked:
                return
            if not (math.isfinite(v) and math.isfinite(w)):
                self._stop("invalid input: release deadman", now, True)
                return
            if not self._active:
                self._last_tick = now
            self._active = True
            self._last_input = now
            self._target_v = _clamp(v, self.max_v)
            self._target_w = _clamp(w, self.max_w)
            self._state = "active"

    def stop(self, reason="input released"):
        with self._lock:
            if not self._closed:
                self._stop(reason, self._clock(), True)

    def tick(self):
        """Called by the simulation worker, independent of Tk's event loop."""
        with self._lock:
            if self._closed:
                return
            now = self._clock()
            self._expire(now)
            dt = min(max(now - self._last_tick, 0), self.period * 2)
            self._last_tick = now
            if self._active:
                self._v = _approach(self._v, self._target_v, self.acceleration * dt)
                self._w = _approach(self._w, self._target_w, self.angular_acceleration * dt)
            self._emit(now)

    def snapshot(self):
        with self._lock:
            return self._sink.snapshot()

    def close(self):
        with self._lock:
            if not self._closed:
                self._stop("closed", self._clock(), True)
                self._closed = True


class SimulationWorker:
    """Runs the local test sink at approximately 20 Hz until closed."""
    def __init__(self, controller):
        self.controller = controller
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True)

    def start(self):
        self._thread.start()

    def _run(self):
        while not self._stop.is_set():
            self.controller.tick()
            self._stop.wait(self.controller.period)

    def close(self):
        self.controller.close()
        self._stop.set()
        if self._thread.is_alive():
            self._thread.join(timeout=1)
