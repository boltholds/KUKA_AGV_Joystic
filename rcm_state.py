"""Receive-only RobotControlManager RobotStatus stream (KMP 2.4.2.HF1).
Wire layout recovered from pubRobotState and embedded robot.proto metadata.
No commands, registration, safety decisions or control integration.
"""
from collections import deque
from datetime import datetime, timezone
import math
import re
import threading
import time

from mapping_preview import _fields

PORT = 5571
TOPIC = b"RobotStatus"
PREFIX = bytes([len(TOPIC)]) + TOPIC
MAX_FRAME = 16 * 1024 * 1024
MAX_CAPTURE = 32 * 1024 * 1024
MAX_SAMPLES = 10
STALE = 3.0
MAP_STATES = ("Готов", "Выполняется", "Завершён", "Ошибка", "Оптимизация")
MAP_TYPES = ("Обычная", "Расширение", "Признаки", "Текстура")
POSE_QUALITY = ("Достоверная", "Не определена", "Недостоверная")
NAV_MODES = ("Неизвестен", "Гибридный", "QR-код")
TASK_STATES = ("Выполняется", "Завершено", "Ошибка")


def _parse(data, types, repeated=()):
    result = {}
    for i, (field, wire, value) in enumerate(_fields(data)):
        expected = types.get(field)
        if i >= 150000 or expected is None or wire not in expected:
            raise ValueError("unexpected field")
        if field in repeated:
            result.setdefault(field, []).append(value)
        elif field in result:
            raise ValueError("duplicate field")
        else:
            result[field] = value
    return result


def _simple(data, ints=(), strings=(), messages=(), floats=(), repeated=()):
    types = {f: (0,) for f in ints}
    types.update({f: (2,) for f in (*strings, *messages)})
    types.update({f: (5,) for f in floats})
    return _parse(data, types, repeated)


def _string(value):
    return value.decode("utf-8", errors="strict")[:2000]


def _int32(value):
    if value >= 1 << 64:
        raise ValueError("invalid integer")
    value &= 0xffffffff
    return value - (1 << 32) if value >= 1 << 31 else value


def _map(data):
    v = _simple(data, (1, 2, 4, 6), (3, 5))
    return dict(wire_empty=not bool(v), status=v.get(1, 0), progress_raw=v.get(2, 0),
                error_info=_string(v.get(3, b"")), type=v.get(4, 0),
                map_name=_string(v.get(5, b"")),
                planner_texture_mapping_status=v.get(6, 0))


def _point(data):
    v = _simple(data, floats=(1, 2))
    xy = v.get(1, 0.), v.get(2, 0.)
    if not all(math.isfinite(x) for x in xy):
        raise ValueError("nonfinite point")
    return xy


def _localizer(data):
    v = _simple(data, (2, 5, 6), (4,), (1, 3), repeated=(3,))
    pose = None
    if 1 in v:
        p = _simple(v[1], messages=(1,), floats=(2,))
        if 1 in p:
            xy = _point(p[1])
            theta = p.get(2, 0.)
            if not math.isfinite(theta):
                raise ValueError("nonfinite heading")
            pose = (*xy, theta)
    return dict(pose=pose, pose_quality=v.get(2, 0),
                pointcloud_count=len(v.get(3, [])), error_info=_string(v.get(4, b"")),
                match_rate=_int32(v.get(5, 0)), pose_source=_int32(v.get(6, 0)))


def _task(data):
    v = _simple(data, (1, 2, 4), (3,))
    return dict(task_id=v.get(1, 0), status=v.get(2, 0),
                task_type=v.get(4, 0), error_info=_string(v.get(3, b"")))


def decode_state(data):
    """Return a diagnostic report, or None for unknown/malformed publications.
    Omitted proto3 scalar fields have protocol defaults only inside a present message.
    """
    if not isinstance(data, bytes) or len(data) > MAX_FRAME or not data.startswith(PREFIX):
        return None
    try:
        types = {f: (2,) for f in (1, 2, 4, 5, 9, 10, 11, 12, 15, 16, 17, 19, 20, 23, 24, 26)}
        types.update({f: (0,) for f in (3, 6, 7, 8, 18, 21, 22, 25)})
        types.update({13: (2, 5), 14: (2, 5)})
        v = _parse(data[len(PREFIX):], types, (9, 10, 13, 14, 19, 20))
        if not any(f in v for f in (1, 2, 4, 5)):
            return None
        timestamp = None
        if 1 in v:
            stamp = _simple(v[1], (1, 2))
            timestamp = stamp.get(1, 0), stamp.get(2, 0)
            if not 0 <= timestamp[1] < 1000000000:
                return None
        return dict(timestamp=timestamp, task=_task(v[2]) if 2 in v else None,
                    nav_mode=v.get(3, 0), mapping=_map(v[4]) if 4 in v else None,
                    localizer=_localizer(v[5]) if 5 in v else None,
                    front_lidar_count=len(v.get(9, [])), rear_lidar_count=len(v.get(10, [])),
                    app_status=_int32(v.get(21, 0)), schedule_platform=v.get(22, 0),
                    app_errors=tuple(_string(x) for x in v.get(19, [])[:100]),
                    routing_errors=tuple(_string(x) for x in v.get(20, [])[:100]))
    except (ValueError, OverflowError):
        return None


class RCMReader:
    def __init__(self, host):
        host = host.strip()
        if not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9.-]{0,252}", host):
            raise ValueError("Проверьте адрес робота")
        self.address = f"tcp://{host}:{PORT}"
        self._stop = threading.Event()
        self._lock = threading.Lock()
        self._thread = threading.Thread(target=self._run, daemon=True, name="rcm-nng")
        self._state = "Подключение"
        self._count = self._decoded = self._size = 0
        self._last = self._report = None
        self._samples = deque()

    def start(self):
        self._thread.start()

    def close(self):
        self._stop.set()

    def _record(self, data):
        if len(data) > MAX_FRAME:
            return
        report = decode_state(data)
        with self._lock:
            self._count += 1
            self._last = time.monotonic()
            self._state = "Приём"
            if report is not None:
                self._decoded += 1
                self._report = (self._last, report)
            while self._samples and (len(self._samples) >= MAX_SAMPLES or
                                     self._size + len(data) > MAX_CAPTURE):
                self._size -= len(self._samples.popleft()[2])
            self._samples.append((self._count, datetime.now(timezone.utc).isoformat(), data))
            self._size += len(data)

    def _run(self):
        try:
            import pynng
        except ImportError:
            with self._lock:
                self._state = "Установите зависимости (pynng)"
            return
        while not self._stop.is_set():
            try:
                # Only SUB, and no application-level request or publication.
                with pynng.Sub0(recv_timeout=500, recv_max_size=MAX_FRAME, recv_buffer_size=2) as sub:
                    sub.subscribe(b"")
                    sub.dial(self.address, block=False)
                    with self._lock:
                        self._state = "Ожидание кадров"
                    while not self._stop.is_set():
                        try:
                            data = sub.recv()
                        except pynng.Timeout:
                            continue
                        if not self._stop.is_set():
                            self._record(data)
            except Exception as exc:
                with self._lock:
                    self._state = "Повтор подключения: " + type(exc).__name__
                self._stop.wait(1)

    def snapshot(self, now=None):
        now = time.monotonic() if now is None else now
        with self._lock:
            age = None if self._last is None else max(0, now - self._last)
            report_age = None if self._report is None else max(0, now - self._report[0])
            closed = self._stop.is_set()
            fresh = (not closed and self._state == "Приём" and
                     report_age is not None and report_age <= STALE)
            state = "Отключено" if closed else self._state
            if state == "Приём" and age > STALE:
                state = "Нет свежих кадров"
            return dict(state=state, frames=self._count, decoded=self._decoded,
                        age=age, report_age=report_age, report=self._report[1] if fresh else None,
                        prefix=self._samples[-1][2][:48].hex(" ") if self._samples else "")

    def samples(self):
        with self._lock:
            return tuple(self._samples)
