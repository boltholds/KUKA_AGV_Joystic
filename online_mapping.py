"""Receive-only diagnostics. NNG points never mark cells free or occupied.

Only native raster frames can drive a local preview plan. No transform into
navigation coordinates and no cross-pose scan registration is assumed.
"""
from collections import deque
from dataclasses import dataclass
import csv
import io
import json
import math
import zipfile

from live_exploration import capture_snapshot, MAX_AGE

MAX_POINTS = 12000
MAX_TRACE = 1000


@dataclass(frozen=True)
class Cloud:
    sequence: int
    received: float
    stamp: tuple
    pose: tuple
    points: tuple
    trace: tuple
    accumulated: int


class OnlineMap:
    def __init__(self):
        self.reset()

    def reset(self):
        self.cloud = None
        self.snapshot = None
        self._source = None
        self._sequence = -1
        self._anchor = None
        self._stamp = None
        self._points = {}
        self._trace = deque(maxlen=MAX_TRACE)
        self.grid_error = "Нет свежего штатного растра"

    def update(self, source, point_record, grid_record, now):
        """Poll latest records; data may arrive from different frames."""
        if source is not self._source:
            self.reset()
            self._source = source
        if source is None or point_record is None or not 0 <= now-point_record[1] <= MAX_AGE:
            self.cloud = None
            self._sequence = -1
            self._anchor = self._stamp = None
            self._points.clear()
            self._trace.clear()
        else:
            seq, received, frame = point_record
            pose = frame.pose_hint
            if seq != self._sequence:
                discontinuity = (self.cloud is None or seq < self._sequence or
                    received-self.cloud.received > MAX_AGE or
                    (self._stamp and frame.stamp != (0,0) and frame.stamp < self._stamp))
                if discontinuity:
                    self._trace.clear()
                    self._anchor = None
                if (pose is None or self._anchor is None or
                    math.dist(pose[:2], self._anchor[:2]) > .005 or
                    abs(math.remainder(pose[2]-self._anchor[2], 2*math.pi)) > .005):
                    self._points.clear()
                    self._anchor = pose
                if pose is None:
                    self._trace.clear()
                else:
                    if not self._trace or math.dist(pose[:2], self._trace[-1][:2]) >= .015:
                        self._trace.append(pose)
                    for x, y in frame.points:
                        key = (round(x/.025), round(y/.025))
                        if len(self._points) < MAX_POINTS or key in self._points:
                            self._points[key] = (x,y)
                self._sequence = seq
                self._stamp = frame.stamp if frame.stamp != (0,0) else None
                self.cloud = Cloud(seq, received, frame.stamp, pose, frame.points,
                                   tuple(self._trace), len(self._points))
        try:
            self.snapshot = capture_snapshot(grid_record if source is not None else None, now, view_only=True)
            self.grid_error = ""
        except ValueError as exc:
            self.snapshot = None
            self.grid_error = str(exc)

    @property
    def source(self):
        return self._source

    def accumulated(self):
        return tuple(self._points.values()) if self.cloud else ()


def frontier_mask(grid):
    """Mark four-neighbor free/unknown boundaries, not traversability."""
    import numpy as np
    p = np.frombuffer(grid.pixels, dtype=np.uint8).reshape(grid.height, grid.width)
    free, unknown = p == 255, (p != 0) & (p != 255)
    adjacent = np.zeros_like(unknown)
    adjacent[1:] |= unknown[:-1]
    adjacent[:-1] |= unknown[1:]
    adjacent[:, 1:] |= unknown[:, :-1]
    adjacent[:, :-1] |= unknown[:, 1:]
    return free & adjacent


def raster_metrics(grid):
    free = grid.pixels.count(255)
    occupied = grid.pixels.count(0)
    unknown = len(grid.pixels)-free-occupied
    return free*grid.resolution**2, occupied*grid.resolution**2, 100*unknown/len(grid.pixels)


def save_diagnostic(path, snapshot=None, cloud=None, endpoint=None):
    """Export a frozen diagnostic, deliberately not a vendor navigable bundle."""
    if snapshot is None and cloud is None:
        raise ValueError("Нет зафиксированных данных")
    meta = {"format":"kuka-online-diagnostic-v1", "registered":False,
            "navigation_enabled":False, "endpoint":endpoint}
    with zipfile.ZipFile(path, "w", compression=zipfile.ZIP_DEFLATED) as z:
        if snapshot is not None:
            g = snapshot.grid
            meta["native_grid"] = {"sequence":snapshot.sequence, "stamp":snapshot.frame.stamp,
                "width":g.width,"height":g.height,"resolution":g.resolution,
                "offset_raw":g.offset,"pose_hint_raw":snapshot.frame.pose_hint,
                "global_map":snapshot.frame.global_map,
                "meaning":"original raster; coordinate convention unverified"}
            z.writestr("native_preview.pgm", f"P5\n{g.width} {g.height}\n255\n".encode()+g.pixels)
        if cloud is not None:
            meta["cloud"] = {"sequence":cloud.sequence,"stamp":cloud.stamp,"pose_hint_raw":cloud.pose,
                             "meaning":"current frame samples; not occupied/free cells"}
            data = io.StringIO()
            writer = csv.writer(data)
            writer.writerow(("x_raw","y_raw"))
            writer.writerows(cloud.points)
            z.writestr("cloud.csv",data.getvalue())
        z.writestr("diagnostic.json",json.dumps(meta,indent=2))
