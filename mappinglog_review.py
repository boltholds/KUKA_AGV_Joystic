"""Offline diagnostic evidence only. Never produces a navigation/occupancy map."""
from collections import Counter
from dataclasses import dataclass
import math
from pathlib import Path

MAX_BYTES = 20 * 1024 * 1024
MAX_BEAMS = 400_000
MAX_SCANS = 1000
RESOLUTION = 0.10
MIN_RANGE = .05
MAX_RANGE = 15.
MARGIN = .20

@dataclass(frozen=True)
class Scan:
    stamp: float
    origin: tuple
    points: tuple

@dataclass(frozen=True)
class Review:
    hits: dict
    crossings: dict
    categories: dict
    scans: int
    returns: int
    resolution: float
    origins: tuple

def finite(values):
    return all(math.isfinite(v) for v in values)

def read_mappinglog(path):
    """Only supported ROBOTLASER70/71 layout; laser pose already in odom frame."""
    path = Path(path)
    if path.stat().st_size > MAX_BYTES:
        raise ValueError("Файл превышает 20 МиБ")
    scans = []
    total = 0
    with path.open('r', encoding='ascii', errors='strict') as stream:
        for i, line in enumerate(stream, 1):
            t = line.split()
            if not t or t[0] == 'BASEODOM':
                continue
            if t[0] not in ('ROBOTLASER70', 'ROBOTLASER71'):
                raise ValueError(f"Строка {i}: неизвестный формат")
            try:
                first, fov, step, limit = map(float, t[2:6])
                n = int(t[8])
                if not (1 <= n <= 8000 and finite((first,fov,step,limit))
                        and 0 < step <= .1 and 0 < fov <= 2*math.pi+.1
                        and 0 < limit <= 100 and abs((n-1)*step-fov) < .02):
                    raise ValueError("геометрия скана")
                rem = int(t[9+n])
                if rem not in (0,n):
                    raise ValueError("число отражений")
                tail = t[10+n+rem:]
                if len(tail) != 11 or tail[-2] != 'rosbag':
                    raise ValueError("поля позы/времени")
                x,y,yaw = map(float,tail[:3])
                stamp = float(tail[-3])
                if not finite((x,y,yaw,stamp)) or max(abs(x),abs(y)) > 10000:
                    raise ValueError("поза")
                ranges = tuple(map(float,t[9:9+n]))
                total += n
                if total > MAX_BEAMS or len(scans) >= MAX_SCANS:
                    raise ValueError("слишком много кадров или лучей")
                points = []
                for j,d in enumerate(ranges):
                    if not math.isfinite(d) or not MIN_RANGE <= d < min(limit,MAX_RANGE):
                        continue
                    a = yaw+first+j*step
                    points.append((x+d*math.cos(a),y+d*math.sin(a)))
                scans.append(Scan(stamp,(x,y),tuple(points)))
            except (ValueError, IndexError, OverflowError) as exc:
                raise ValueError(f"Строка {i}: {exc}") from exc
    if not scans:
        raise ValueError("Нет поддерживаемых лазерных кадров")
    return tuple(scans)

def cell(point, res):
    return tuple(math.floor(v/res) for v in point)

def ray_cells(start, end):
    """Integer grid traversal; endpoints are excluded by caller."""
    x,y = start
    x2,y2 = end
    dx,dy = abs(x2-x),-abs(y2-y)
    sx,sy = (1 if x<x2 else -1),(1 if y<y2 else -1)
    err = dx+dy
    while (x,y) != (x2,y2):
        yield x,y
        e = 2*err
        if e>=dy:
            err+=dy; x+=sx
        if e<=dx:
            err+=dx; y+=sy

def analyze(scans, res=RESOLUTION):
    """Independent 1-second bins. Crossing evidence is NOT free-space output."""
    if not .05 <= res <= .25:
        raise ValueError("Недопустимый размер ячейки")
    scans = tuple(scans)
    if not scans:
        raise ValueError("Нет сканов")
    bins = {}
    count = 0
    for scan in scans:
        hits, through = bins.setdefault(math.floor(scan.stamp), (set(),set()))
        start = cell(scan.origin,res)
        for endpoint in scan.points:
            dest = cell(endpoint,res)
            hits.add(dest)
            count += 1
            # Thin rays for bounded runtime, keep all endpoint observations.
        for endpoint in scan.points[::4]:
            dest = cell(endpoint,res)
            ray = list(ray_cells(start,dest))
            margin = math.ceil(MARGIN/res)+1
            through.update(ray[margin:-margin])
    hit_votes,cross_votes = Counter(),Counter()
    for hits,through in bins.values():
        hit_votes.update(hits)
        # Exclude near-hit cells in same time bin to tolerate alignment noise.
        near = {(x+dx,y+dy) for x,y in hits for dx in (-1,0,1) for dy in (-1,0,1)}
        cross_votes.update(through-near)
    categories={}
    for p,h in hit_votes.items():
        c=cross_votes[p]
        if c>=3 and c>h:
            categories[p]='conflict'
        elif h>=3 and c==0:
            categories[p]='repeated'
        else:
            categories[p]='uncertain'
    return Review(dict(hit_votes), {k:cross_votes[k] for k in hit_votes},categories,
                  len(scans),count,res,tuple(s.origin for s in scans))

COLORS = {'repeated': (92,210,177), 'conflict': (243,167,77),
          'uncertain': (119,138,159), 'raw': (92,210,177)}
def render(review, classified=True, width=520, height=440, bounds=None):
    """Both panes use the same bounds; background means no endpoint shown."""
    if not review.hits:
        raise ValueError("Нет пригодных отражений")
    points = tuple(review.hits)+tuple(cell(p,review.resolution) for p in review.origins)
    xmin=min(x for x,y in points); xmax=max(x for x,y in points)
    ymin=min(y for x,y in points); ymax=max(y for x,y in points)
    if bounds is not None: xmin,xmax,ymin,ymax=bounds
    scale=min((width-24)/max(1,xmax-xmin+1),(height-24)/max(1,ymax-ymin+1))
    ox=(width-scale*(xmax-xmin+1))/2
    oy=(height-scale*(ymax-ymin+1))/2
    data=bytearray(bytes((18,30,40))*(width*height))
    def dot(p,color):
        x,y=p
        ix=int(ox+(x-xmin)*scale)
        iy=height-1-int(oy+(y-ymin)*scale)
        radius=max(1,min(3,int(scale/2)))
        for yy in range(max(0,iy-radius),min(height,iy+radius+1)):
            for xx in range(max(0,ix-radius),min(width,ix+radius+1)):
                k=(yy*width+xx)*3; data[k:k+3]=bytes(color)
    for category in ('uncertain','repeated','conflict') if classified else ('raw',):
        for p,kind in review.categories.items():
            if not classified or kind==category:
                dot(p,COLORS[category])
    for origin in review.origins:
        dot(cell(origin,review.resolution),(126,166,243))
    return f"P6\n{width} {height}\n255\n".encode()+data
