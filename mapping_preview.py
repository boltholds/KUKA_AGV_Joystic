"""Schema-based KUKA map stream decoder. All coordinates remain provisional."""
from dataclasses import dataclass
import math
import struct

TOPIC = b"protobuf/map_raw"
PREFIX = bytes([len(TOPIC)]) + TOPIC
MAX_PREVIEW_BYTES = 16 * 1024 * 1024
MAX_POINTS = 50_000


@dataclass(frozen=True)
class Grid:
    width: int
    height: int
    resolution: float
    offset: tuple
    pixels: bytes

    @property
    def raster_ready(self):
        return (0 < self.width <= 10000 and 0 < self.height <= 10000
                and 0.001 <= self.resolution <= 10
                and len(self.pixels) == self.width * self.height)


@dataclass(frozen=True)
class Preview:
    stamp: tuple
    pose_hint: tuple
    points: tuple
    grid: Grid = None
    global_map: bool = False
    reflective_posts: tuple = ()
    qr_codes: tuple = ()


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


def _pose(data):
    hint = _unique(data, {1: 2, 2: 5})
    xy = _xy(hint.get(1, b""))
    yaw = hint.get(2, 0.)
    if not math.isfinite(yaw) or abs(yaw) > 2 * math.pi + .001:
        raise ValueError("invalid yaw")
    return (*xy, yaw)


def _grid(data):
    fields = _unique(data, {1: 0, 2: 0, 3: 2, 4: 5, 5: 2})
    resolution = fields.get(4, 0.)
    if not math.isfinite(resolution) or resolution < 0:
        raise ValueError("invalid resolution")
    return Grid(fields.get(2, 0), fields.get(1, 0), resolution,
                _xy(fields.get(3, b"")), bytes(fields.get(5, b"")))


def _feature(data):
    fields = _unique(data, {1: 2, 2: 2})
    tag = bytes(fields.get(1, b"")).decode("utf-8")
    if len(tag) > 1024:
        raise ValueError("feature name too long")
    return tag, _pose(fields.get(2, b""))


def decode_preview(data):
    """Decode known fields, without registering mapper coordinates to ROS/VDA."""
    if len(data) > MAX_PREVIEW_BYTES or not data.startswith(PREFIX):
        return None
    try:
        meta, points, posts, codes = {}, [], [], []
        for field, wire, value in _fields(memoryview(data)[len(PREFIX):]):
            if wire != (0 if field == 5 else 2) or field not in range(1, 8):
                raise ValueError("unexpected envelope")
            if field == 4:
                if len(points) >= MAX_POINTS:
                    raise ValueError("too many points")
                points.append(_xy(value))
            elif field in (6, 7):
                target = posts if field == 6 else codes
                if len(target) >= 5000:
                    raise ValueError("too many features")
                target.append(_feature(value))
            else:
                if field in meta:
                    raise ValueError("duplicate metadata")
                meta[field] = value
        grid = _grid(meta.get(2, b""))
        if not points and not grid.pixels:
            return None
        stamp = _unique(meta.get(1, b""), {1: 0, 2: 0})
        if stamp.get(2, 0) >= 1_000_000_000 or meta.get(5, 0) not in (0, 1):
            return None
        pose = _pose(meta[3]) if 3 in meta else None
        if points and pose is None and not grid.pixels:
            return None
        return Preview((stamp.get(1, 0), stamp.get(2, 0)), pose, tuple(points),
                       grid, bool(meta.get(5, 0)), tuple(posts), tuple(codes))
    except (ValueError, struct.error):
        return None


def grayscale_ppm(pixels, width, height, max_width, max_height):
    """Fit an unregistered top-down raster, preserving aspect ratio."""
    if width <= 0 or height <= 0 or len(pixels) != width*height:
        raise ValueError("Invalid raster")
    ratio = min(max_width/width, max_height/height)
    w, h = max(1, int(width*ratio)), max(1, int(height*ratio))
    xs = [min(width-1, x*width//w) for x in range(w)]
    rows = bytearray()
    for y in range(h):
        row = pixels[(y*height//h)*width:((y*height//h)+1)*width]
        rows.extend(row[x] for x in xs)
    return f"P5\n{w} {h}\n255\n".encode() + rows, w, h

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
