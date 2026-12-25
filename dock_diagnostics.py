"""Experimental, operator-seeded scan/template comparison; never for control."""
from dataclasses import dataclass
import math
from pathlib import Path
import xml.etree.ElementTree as ET

STEP = .012
TOL = .022
CELL = .025


@dataclass(frozen=True)
class Model:
    name: str
    legs: tuple
    free: tuple
    samples: tuple


def _polygons(node, name):
    result = []
    for shape in node.findall(f'attribute[@name="{name}"]/layer/shape'):
        pose = shape.find("transformationToParent/pose")
        if pose is not None and any(float(pose.get(k, 0)) != 0 for k in ("x", "y", "theta")):
            raise ValueError("Only identity model transforms supported")
        points = tuple(tuple(map(float, s.split(","))) for s in shape.find("polygon").attrib["points"].split())
        if len(points) < 2 or any(len(p) != 2 or not all(math.isfinite(v) and abs(v) <= 2 for v in p) for p in points):
            raise ValueError("Invalid polygon")
        result.append(points)
    return tuple(result)


def load_model(path=None):
    root = ET.parse(path or Path(__file__).with_name("charge_line.xml")).getroot()
    node = root.find("children/navLoadInfo")
    pose = node.find("transformationToParent/pose")
    if pose is None or any(float(pose.get(k, 0)) != 0 for k in ("x", "y", "theta")):
        raise ValueError("Only identity model transforms supported")
    legs, free = _polygons(node, "detectionModel"), _polygons(node, "freespaceModel")
    if len(legs) != 5 or len(free) != 1:
        raise ValueError("Unexpected Cradle43FWD layout")
    samples = []
    for leg in legs:
        pts = set()
        for (x,y),(u,v) in zip(leg, leg[1:]):
            n = max(1, math.ceil(math.hypot(u-x,v-y)/STEP))
            pts.update((round(x+(u-x)*i/n,5), round(y+(v-y)*i/n,5)) for i in range(n+1))
        samples.append(tuple(sorted(pts)))
    return Model(node.attrib["name"], legs, free, tuple(samples))


def transform(pt, pose):
    x,y,a = pose
    u,v = pt
    return x+math.cos(a)*u-math.sin(a)*v, y+math.sin(a)*u+math.cos(a)*v


@dataclass(frozen=True)
class Fit:
    pose: tuple
    coverage: float
    legs: tuple
    tips: tuple
    rms: float
    accepted: bool


def fit_model(model, points, seed):
    """Bounded search near clicked centre and chosen angle in robot coordinates.
    Coverage is geometric sample support, not probability or KUKA score.
    No unobserved/free-space inference and no global station search.
    """
    sx,sy,sa = seed
    grid = {}
    for x,y in points:
        if math.isfinite(x) and math.isfinite(y) and math.hypot(x-sx,y-sy) <= .65:
            grid.setdefault((math.floor(x/CELL),math.floor(y/CELL)),[]).append((x,y))
    if not grid:
        return None

    def nearest(x,y):
        ix,iy = math.floor(x/CELL), math.floor(y/CELL)
        best = TOL*TOL
        for i in range(ix-1,ix+2):
            for j in range(iy-1,iy+2):
                for u,v in grid.get((i,j),()):
                    best = min(best,(u-x)**2+(v-y)**2)
        return best

    def evaluate(x,y,a):
        c,s = math.cos(a),math.sin(a)
        def dist(u,v):
            return nearest(x+c*u-s*v,y+s*u+c*v)
        values = [tuple(dist(*p) for p in leg) for leg in model.samples]
        legs = tuple(sum(v<TOL*TOL for v in leg)/len(leg) for leg in values)
        tips = tuple(dist(.0515,v)<TOL*TOL for v in (.155,-.155))
        coverage = sum(legs)/len(legs)
        rms = math.sqrt(sum(sum(leg)/len(leg) for leg in values)/len(values))
        # Refuse a flat wall or poorly supported contour; thresholds experimental.
        accepted = min(legs)>=.55 and coverage>=.72 and all(tips)
        return Fit((x,y,a),coverage,legs,tips,rms,accepted)

    best = None
    def consider(x,y,a):
        nonlocal best
        if abs(x-sx)>.205 or abs(y-sy)>.205 or abs(a-sa)>math.radians(21):
            return
        f = evaluate(x,y,a)
        key = (f.accepted, sum(f.tips), f.coverage, -f.rms)
        if best is None or key > (best.accepted, sum(best.tips), best.coverage, -best.rms):
            best = f

    for i in range(-4,5):
        for j in range(-4,5):
            for k in range(-2,3):
                consider(sx+.05*i,sy+.05*j,sa+math.radians(10*k))
    if best is None:
        return None
    x,y,a = best.pose
    for i in range(-3,4):
        for j in range(-3,4):
            for k in range(-2,3):
                consider(x+.01*i,y+.01*j,a+math.radians(2*k))
    return best
