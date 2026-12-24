"""Receive-only native mapping preview transport."""
from collections import deque
from datetime import datetime, timezone
import json
import re
import threading
import time
import zipfile
from mapping_preview import decode_preview
from dataclasses import replace
import math

PORT = 5573
MAX_FRAME = 16 * 1024 * 1024
MAX_CAPTURE = 32 * 1024 * 1024
MAX_SAMPLES = 10
MAX_GRID_CAPTURE = 32 * 1024 * 1024
MAX_GRID_SAMPLES = 8
MAX_ACCUMULATED = 12000


class MappingReader:
    def __init__(self, host):
        host = host.strip()
        if not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9.-]{0,252}", host):
            raise ValueError("Check robot host (IPv4 or DNS name)")
        self.address = f"tcp://{host}:{PORT}"
        self._stop = threading.Event()
        self._lock = threading.Lock()
        self._thread = threading.Thread(target=self._run, daemon=True, name="mapping-nng")
        self._state = "Connecting"
        self._count = 0
        self._total = 0
        self._last = None
        self._samples = deque()
        self._size = 0
        self._preview = None
        self._decoded = 0
        self._grid_samples = deque()
        self._grid_bytes = 0
        self._grid_count = 0
        self._grid_preview = None
        self._accum = {}
        self._accum_pose = None
        self._accum_preview = None

    def start(self):
        self._thread.start()

    def close(self):
        # Receive timeout and nonblocking dial allow worker to exit independently.
        self._stop.set()

    def _set_state(self, state):
        with self._lock:
            self._state = state

    def _record(self, data):
        if len(data) > MAX_FRAME:
            return
        decoded = decode_preview(data)
        with self._lock:
            self._count += 1
            self._total += len(data)
            now = time.monotonic()
            gap = self._last is None or now-self._last > 3
            if gap:
                self._grid_preview = None
            self._last = now
            self._state = "Receiving"
            if decoded is not None:
                self._decoded += 1
                self._preview = (self._count, self._last, decoded)
                pose = decoded.pose_hint
                # No cross-pose registration is assumed. Stationary diagnostic only.
                if (gap or pose is None or self._accum_pose is None or
                        math.dist(pose[:2], self._accum_pose[:2]) > .005 or
                        abs(pose[2]-self._accum_pose[2]) > .005):
                    self._accum.clear()
                    self._accum_pose = pose
                if pose is not None:
                    for x, y in decoded.points:
                        key = (round(x/.025), round(y/.025))
                        if len(self._accum) >= MAX_ACCUMULATED and key not in self._accum:
                            break
                        self._accum[key] = (x, y)
                self._accum_preview = (self._count, self._last,
                                       replace(decoded, points=tuple(self._accum.values())))
                if decoded.grid and decoded.grid.pixels:
                    self._grid_count += 1
                    self._grid_preview = (self._count, self._last, decoded)
                    while self._grid_samples and (len(self._grid_samples) >= MAX_GRID_SAMPLES or
                           self._grid_bytes + len(data) > MAX_GRID_CAPTURE):
                        self._grid_bytes -= len(self._grid_samples.popleft()[2])
                    self._grid_samples.append((self._count, datetime.now(timezone.utc).isoformat(), data))
                    self._grid_bytes += len(data)
            while self._samples and (len(self._samples) >= MAX_SAMPLES or
                                     self._size + len(data) > MAX_CAPTURE):
                self._size -= len(self._samples.popleft()[2])
            self._samples.append((self._count, datetime.now(timezone.utc).isoformat(), data))
            self._size += len(data)

    def _run(self):
        try:
            import pynng
        except ImportError:
            self._set_state("Install requirements.txt (pynng unavailable)")
            return
        while not self._stop.is_set():
            try:
                # Native NNG SUB socket only; no application messages are sent.
                with pynng.Sub0(recv_timeout=500, recv_max_size=MAX_FRAME,
                                recv_buffer_size=2) as sub:
                    sub.subscribe(b"")
                    sub.dial(self.address, block=False)
                    self._set_state("Waiting for frames")
                    while not self._stop.is_set():
                        try:
                            data = sub.recv()
                        except pynng.Timeout:
                            continue
                        if not self._stop.is_set():
                            self._record(data)
            except Exception as exc:
                with self._lock:
                    self._grid_preview = None
                    self._state = "Retrying: " + type(exc).__name__
                self._stop.wait(1)

    def status(self, now=None):
        now = time.monotonic() if now is None else now
        with self._lock:
            state = "Disconnected" if self._stop.is_set() else self._state
            age = None if self._last is None else max(0, now - self._last)
            if state == "Receiving" and age is not None and age > 3:
                state = "Waiting for new frames"
            return {
                "endpoint": self.address, "state": state, "frames": self._count,
                "bytes": self._total, "age": age, "saved": len(self._samples),
                "saved_bytes": self._size,
                "decoded_frames": self._decoded,
                "grid_frames": self._grid_count,
                "grid_saved": len(self._grid_samples),
                "accumulated_points": len(self._accum),
                "preview_points": len(self._preview[2].points) if self._preview else 0,
                "prefix": self._samples[-1][2][:48].hex(" ") if self._samples else "",
            }

    def preview(self, accumulated=False):
        with self._lock:
            return self._accum_preview if accumulated else self._preview

    def grid_preview(self):
        """Latest grid-bearing frame only; retains its own pose and receipt time."""
        with self._lock:
            return None if self._stop.is_set() else self._grid_preview

    def reset_accumulation(self):
        with self._lock:
            self._accum.clear()
            self._accum_pose = None
            self._accum_preview = self._preview

    def samples(self):
        with self._lock:
            by_sequence = {x[0]: x for x in (*self._samples, *self._grid_samples)}
            return tuple(by_sequence[k] for k in sorted(by_sequence))


def write_capture(path, endpoint, samples):
    """Preserve message boundaries and exact bytes; no decoding or robot writes."""
    if not samples:
        raise ValueError("No NNG frames received")
    manifest = {"endpoint": endpoint, "format": "unknown", "frames": []}
    with zipfile.ZipFile(path, "w", compression=zipfile.ZIP_STORED) as archive:
        for sequence, received, data in samples:
            name = f"frame_{sequence:08d}.bin"
            archive.writestr(name, data)
            manifest["frames"].append({"file": name, "sequence": sequence,
                                       "received_utc": received, "bytes": len(data)})
        archive.writestr("manifest.json", json.dumps(manifest, indent=2))
