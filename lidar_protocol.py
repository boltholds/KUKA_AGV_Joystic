"""Validated, robot-relative diagnostic data; never used for motion."""
from dataclasses import dataclass
import base64
import json
import math
import struct

PREFIX = b"KUKA_LIDAR "
MAX_LINE = 200000
HEADER = struct.Struct("<IIQ7fI")
EXTRINSICS = {"front": (.422, 0., 0.), "rear": (-.410, 0., math.pi)}
RESOLUTION = .05


@dataclass(frozen=True)
class Scan:
    stamp: int
    amin: float
    increment: float
    scan_time: float
    rmin: float
    rmax: float
    ranges: tuple
    intensities: tuple

    @property
    def count(self):
        return len(self.ranges)

    def valid(self):
        return ((i, r) for i, r in enumerate(self.ranges)
                if math.isfinite(r) and self.rmin <= r <= self.rmax)


def decode_scan(value):
    if value is None:
        return None
    if not isinstance(value, str) or len(value) > 86000:
        raise ValueError("Invalid scan encoding")
    raw = base64.b64decode(value, validate=True)
    if len(raw) < HEADER.size:
        raise ValueError("Short header")
    version, seq, stamp, amin, amax, inc, ti, st, rmin, rmax, n = HEADER.unpack_from(raw)
    if not 1 <= n <= 8000 or len(raw) != HEADER.size + 8*n:
        raise ValueError("Invalid scan length")
    if not all(math.isfinite(v) for v in (amin, amax, inc, ti, st, rmin, rmax)):
        raise ValueError("Nonfinite scan metadata")
    if stamp <= 0 or not 0 < inc <= .2 or not 0 < st <= 2 or not 0 <= rmin < rmax <= 100:
        raise ValueError("Unexpected scan metadata")
    if abs(amin) > 2*math.pi or abs(amax) > 2*math.pi or abs(amin+(n-1)*inc-amax) > max(.01, inc*2):
        raise ValueError("Inconsistent scan angles")
    ranges = struct.unpack_from("<%df" % n, raw, HEADER.size)
    intensities = struct.unpack_from("<%df" % n, raw, HEADER.size+4*n)
    return Scan(stamp, amin, inc, st, rmin, rmax, ranges, intensities)


def finite(v):
    return type(v) in (float, int) and math.isfinite(v)


def parse_record(line):
    if len(line) > MAX_LINE or not line.startswith(PREFIX):
        raise ValueError("Unexpected lidar stream line")
    obj = json.loads(line[len(PREFIX):])
    if not isinstance(obj, dict) or obj.get("schema") != 1 or not finite(obj.get("wall_ms")):
        raise ValueError("Invalid envelope")
    scans = obj.get("scans")
    if not isinstance(scans, dict) or set(scans) != set(EXTRINSICS):
        raise ValueError("Invalid scan names")
    decoded = {k: decode_scan(v) for k, v in scans.items()}
    odom = obj.get("odom")
    if odom is not None:
        if not isinstance(odom, dict) or not all(finite(odom.get(k)) for k in ("stamp_ms", "x", "y", "yaw")) or not all(isinstance(odom.get(k), str) for k in ("frame", "child")):
            raise ValueError("Invalid odometry")
    detector = obj.get("detector")
    if detector is not None:
        if not isinstance(detector, dict) or set(detector) != {"result", "pose"}:
            raise ValueError("Invalid detector envelope")
        for key, fields in (
            ("result", ("x", "y", "theta", "score", "received_ms")),
            ("pose", ("rotation_x", "rotation_y", "rotation_theta", "charging_x",
                      "charging_y", "charging_theta", "received_ms", "stamp_ms")),
        ):
            item = detector[key]
            if item is not None and (not isinstance(item, dict)
                    or not all(finite(item.get(k)) for k in fields)
                    or (key == "pose" and not isinstance(item.get("frame"), str))):
                raise ValueError("Invalid detector record")
    return obj, decoded


def fresh(stamp, wall_ms, limit=500):
    return -100 <= wall_ms-stamp <= limit


def points(scan, name):
    dx, dy, yaw = EXTRINSICS[name]
    for i, r in scan.valid():
        a = scan.amin + i*scan.increment + yaw
        yield dx + r*math.cos(a), dy + r*math.sin(a)


def raster_cells(pts, resolution=RESOLUTION):
    return {(math.floor(x/resolution), math.floor(y/resolution)) for x, y in pts}


def relative_pose(x, y, odom):
    dx, dy = x-odom["x"], y-odom["y"]
    a = odom["yaw"]
    return math.cos(a)*dx+math.sin(a)*dy, -math.sin(a)*dx+math.cos(a)*dy
