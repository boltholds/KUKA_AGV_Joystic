"""Experimental incremental scan-to-submap SLAM; no robot commands or map activation."""
from collections import deque
import json
import math
import zipfile

import numpy as np
from icp_review import align, apply, _geometry, _thin, MAX_POINTS, MAX_REF
from lidar_protocol import EXTRINSICS
from pose_graph import PoseGraph, compose

RESOLUTION = .05
MAX_RADIUS = 50.
MAX_CELLS = 250000
MAX_RAYS = 160  # per lidar, per accepted observation
MAX_PIXELS = 4_100_000


def cell(x, y):
    return math.floor(x / RESOLUTION), math.floor(y / RESOLUTION)


def ray(a, b):
    """Integer Bresenham; include start, exclude the occupied endpoint."""
    x, y = a; u, v = b
    dx, dy = abs(u-x), -abs(v-y)
    sx, sy = (1 if x<u else -1), (1 if y<v else -1)
    err = dx+dy
    while (x,y) != (u,v):
        yield x,y
        twice = 2*err
        if twice >= dy:
            err += dy; x += sx
        if twice <= dx:
            err += dx; y += sy


def state(score):
    # Two positive observations or three unobstructed ray observations.
    return 0 if score >= 6 else 255 if score <= -6 else 128


class Occupancy:
    def __init__(self):
        self.scores = {}

    def integrate(self, beams):
        hits, free = set(), set()
        for origin, endpoint in beams:
            if not all(math.isfinite(z) for z in (*origin, *endpoint)):
                raise ValueError('Nonfinite beam')
            if max(math.hypot(*origin), math.hypot(*endpoint)) > MAX_RADIUS:
                continue
            a,b = cell(*origin), cell(*endpoint)
            if a == b:
                continue
            hits.add(b)
            free.update(ray(a,b))
        free.difference_update(hits)
        changed = hits | free
        if len(self.scores) + sum(p not in self.scores for p in changed) > MAX_CELLS:
            return False
        for p in hits:
            self.scores[p] = min(12, self.scores.get(p,0)+3)
        for p in free:
            self.scores[p] = max(-12, self.scores.get(p,0)-2)
        return True

    def snapshot(self):
        return tuple((x,y,state(s)) for (x,y),s in self.scores.items())


def beams_from_scans(scans):
    """Return robot-frame paired endpoints and actual sensor ray origins."""
    beams = []
    for name, scan in scans.items():
        sx,sy,sa = EXTRINSICS[name]
        ranges = [(i,r) for i,r in scan.valid() if max(.05,scan.rmin)<=r<min(15.,scan.rmax)]
        if len(ranges)>MAX_RAYS:
            ranges = [ranges[i] for i in np.linspace(0,len(ranges)-1,MAX_RAYS,dtype=int)]
        for i,r in ranges:
            a = scan.amin+i*scan.increment+sa
            beams.append(((sx,sy),(sx+r*math.cos(a),sy+r*math.sin(a))))
    return np.asarray(beams,dtype=float).reshape(-1,2,2)


class IncrementalSLAM:
    def __init__(self):
        self.grid = Occupancy()
        self.graph = PoseGraph()
        self.loop_applied = False
        self.loop_result = "Ожидание повторного посещения"
        self.reference = deque(maxlen=4)
        self.angle = 0.
        self.shift = np.zeros(2)
        self.pose = None
        self.last_stamp = None
        self.trail = []
        self.accepted = self.rejected = 0
        self.rms = None
        self.cells = ()
        self.reason = 'Ожидание геометрии'
        self.full = False

    def update(self, scans, odom, stamp):
        # Mapping cadence is independent of the motion command loop.
        if self.loop_applied: return False
        if self.last_stamp is not None and stamp-self.last_stamp < 350:
            return False
        self.last_stamp = stamp
        beams = beams_from_scans(scans)
        endpoints = beams[:,1,:]
        if not _geometry(endpoints):
            self.rejected += 1; self.reason = 'Недостаточно геометрии ICP'; return False
        yaw = odom[2]+self.angle
        origin = apply(odom[:2], self.angle, self.shift)
        world = apply(beams.reshape(-1,2),yaw,origin).reshape(-1,2,2)
        da, ds, rms = 0., np.zeros(2), None
        if self.reference:
            reference = _thin(np.concatenate(self.reference),MAX_REF)
            result = align(world[:,1,:],reference,origin)
            if result is None:
                self.rejected += 1; self.reason = 'ICP: кадр отклонён'; return False
            da,ds,rms = result
            world = (apply(world.reshape(-1,2)-origin,da,ds)+origin).reshape(-1,2,2)
        corrected = origin+ds
        if not self.grid.integrate(world):
            self.full = True; self.reason = 'Лимит растра SLAM'; return False
        self.shift = apply(self.shift-origin,da,origin+ds)
        self.angle += da
        self.pose = (float(corrected[0]),float(corrected[1]),float(yaw+da))
        self.reference.append(_thin(world[:,1,:],MAX_POINTS))
        self.trail.append(self.pose)
        self.graph.record(self.pose,beams)
        self.accepted += 1
        self.rms = rms
        self.cells = self.grid.snapshot()
        self.reason = 'SLAM: ICP + растр' if rms is not None else 'SLAM: первый кадр'
        return True

    def finalize(self):
        """One final graph optimization and full replay, never partial mutation."""
        if self.loop_applied: return True
        if self.graph.truncated:
            self.loop_result="Лимит истории: без глобальной коррекции"; return False
        if not self.graph.loops:
            self.loop_result="Нет подтверждённых петель"; return False
        poses=self.graph.refine()
        if poses is None:
            self.loop_result="Граф отклонён: исходный растр сохранён"; return False
        grid=Occupancy(); trail=[]
        for idx,rel,beams in self.graph.observations:
            pose=compose(poses[idx],rel)
            if math.hypot(*pose[:2])>MAX_RADIUS:
                self.loop_result="Лимит области: исходный растр сохранён"; return False
            world=apply(beams.reshape(-1,2),pose[2],pose[:2]).reshape(-1,2,2)
            if not grid.integrate(world):
                self.loop_result="Лимит растра: исходный растр сохранён"; return False
            trail.append(tuple(map(float,pose)))
        if not trail or len(trail)!=self.accepted:
            self.loop_result="Неполная история: исходный растр сохранён"; return False
        self.grid=grid; self.cells=grid.snapshot(); self.trail=trail; self.pose=trail[-1]
        self.loop_applied=True; self.loop_result="Граф оптимизирован, растр перестроен"
        return True


def raster(cells):
    """PGM raster with row zero at max y; origin is lower-left cell corner."""
    if not cells: raise ValueError('Нет данных растра SLAM')
    xmin=min(x for x,y,v in cells); xmax=max(x for x,y,v in cells)
    ymin=min(y for x,y,v in cells); ymax=max(y for x,y,v in cells)
    w,h=xmax-xmin+1,ymax-ymin+1
    if w*h>MAX_PIXELS: raise ValueError('Растр превышает лимит')
    image=np.full((h,w),128,dtype=np.uint8)
    for x,y,v in cells: image[ymax-y,x-xmin]=v
    return image,(xmin*RESOLUTION,ymin*RESOLUTION)


def save_preview(path,snapshot):
    image,origin = raster(snapshot['occupancy'])
    h,w=image.shape
    meta={'schema':'kuka-slam-preview-v1','navigation_usable':False,
          'resolution':RESOLUTION,'origin':list(origin),'width':w,'height':h,
          'encoding':{'occupied':0,'unknown':128,'free_observed':255},
          'frame':'initial_odom_local','accepted':snapshot['slam_accepted'],
          'rejected':snapshot['slam_rejected'],'loop_closure':bool(snapshot.get('loop_closure')),
          'loop_constraints':snapshot.get('loop_constraints',0),
          'graph_nodes':snapshot.get('graph_nodes',0),
          'loop_result':snapshot.get('loop_result','not recorded')}
    with zipfile.ZipFile(path,'x',compression=zipfile.ZIP_DEFLATED) as z:
        z.writestr('preview.pgm',f'P5\n{w} {h}\n255\n'.encode()+image.tobytes())
        z.writestr('provenance.json',json.dumps(meta,indent=2,allow_nan=False))
