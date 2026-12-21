"""Partial decoder for the observed KUKA protobuf/map_raw preview.

Only the observed timestamp, XY point records and pose-shaped field are
interpreted. No occupancy, frame ID or navigational semantics are inferred.
"""
from dataclasses import dataclass
import math
import struct

TOPIC = b"protobuf/map_raw"
PREFIX = bytes([len(TOPIC)]) + TOPIC
MAX_PREVIEW_BYTES = 2 * 1024 * 1024
MAX_POINTS = 50_000


@dataclass(frozen=True)
class Preview:
    stamp: tuple
    pose_hint: tuple
    points: tuple


def _varint(data, i):
    value = 0
    for shift in range(0, 70, 7):
        if i >= len(data):
            raise ValueError("truncated varint")
        b = data[i]
        i += 1
        value |= (b & 127) << shift
        if b < 128:
            if value >= 1 << 64:
                raise ValueError("varint overflow")
            return value, i
    raise ValueError("varint overflow")


def _fields(data):
    i = 0
    while i < len(data):
        tag, i = _varint(data, i)
        field, wire = tag >> 3, tag & 7
        if not 0 < field < (1 << 29):
            raise ValueError("invalid tag")
        if wire == 0:
            value, i = _varint(data, i)
        elif wire == 2:
            length, i = _varint(data, i)
            end = i + length
            if end > len(data):
                raise ValueError("truncated record")
            value = data[i:end]
            i = end
        elif wire == 5:
            if i + 4 > len(data):
                raise ValueError("truncated float")
            value = struct.unpack_from("<f", data, i)[0]
            i += 4
        else:
            raise ValueError("unexpected wire type")
        yield field, wire, value


def _unique(data, types):
    result = {}
    for field, wire, value in _fields(data):
        if types.get(field) != wire or field in result:
            raise ValueError("unexpected field")
        result[field] = value
    return result


def _xy(data):
    # Protobuf omits fields with default zero values.
    values = _unique(data, {1: 5, 2: 5})
    pair = values.get(1, 0.), values.get(2, 0.)
    if not all(math.isfinite(v) and abs(v) <= 10000 for v in pair):
        raise ValueError("invalid XY")
    return pair


def decode_preview(data):
    """Return preview or None for unknown/invalid payload; never partially decode."""
    if len(data) > MAX_PREVIEW_BYTES or not data.startswith(PREFIX):
        return None
    try:
        meta, points = {}, []
        for field, wire, value in _fields(memoryview(data)[len(PREFIX):]):
            if wire != 2 or field not in (1, 2, 3, 4):
                raise ValueError("unexpected envelope")
            if field == 4:
                if len(points) >= MAX_POINTS:
                    raise ValueError("too many points")
                points.append(_xy(value))
            else:
                if field in meta:
                    raise ValueError("duplicate metadata")
                meta[field] = value
        if not points or set(meta) != {1, 2, 3}:
            return None
        stamp = _unique(meta[1], {1: 0, 2: 0})
        if 1 not in stamp or stamp.get(2, 0) >= 1_000_000_000:
            return None
        # Field 2 is opaque: the samples do not establish its meaning.
        hint = _unique(meta[3], {1: 2, 2: 5})
        if 1 not in hint:
            return None
        xy = _xy(hint[1])
        yaw = hint.get(2, 0.)
        if not math.isfinite(yaw) or abs(yaw) > 2 * math.pi + .001:
            return None
        return Preview((stamp[1], stamp.get(2, 0)), (*xy, yaw), tuple(points))
    except (ValueError, struct.error):
        return None


def preview_ppm(points, view):
    """Rasterize observed samples, not occupied or free cells, into a Tk PPM."""
    # Bound rendering cost even on very large displays.
    width = max(1, min(1600, int(view.width)))
    height = max(1, min(1200, int(view.height)))
    sx, sy = width / view.width, height / view.height
    pixels = bytearray(b"\x11\x1e\x29" * (width * height))
    color = b"\x65\xd6\xb1"
    stride = max(1, (len(points) + 4999) // 5000)
    for x, y in points[::stride]:
        px, py = view.screen(x, y)
        ix, iy = math.floor(px * sx), math.floor(py * sy)
        if 0 <= ix < width and 0 <= iy < height:
            for yy in range(max(0, iy-1), min(height, iy+2)):
                for xx in range(max(0, ix-1), min(width, ix+2)):
                    index = (yy * width + xx) * 3
                    pixels[index:index+3] = color
    return f"P6\n{width} {height}\n255\n".encode() + pixels
