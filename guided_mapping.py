"""Operator-selected goals and zones on a frozen raster. No device I/O."""
from dataclasses import dataclass
from hashlib import sha256
import heapq
import math
import numpy as np

from exploration import MAX_PLAN_CELLS, PREVIEW_BUFFER_M
from map_view import AGV_LENGTH_M, AGV_WIDTH_M

MAX_GOALS = 20
MAX_ZONES = 8  # per kind
MAX_VERTICES = 24
MAX_EXPANSIONS = 500_000


@dataclass(frozen=True)
class GuidedPlan:
    path: tuple
    reached: int
    status: str
    radius_cells: int
    length_m: float
    candidate_cells: int

    @property
    def complete(self):
        return self.status == "complete"


def validate_raster(raster):
    w,h,r = raster.width,raster.height,raster.resolution
    if not (type(w) is int and type(h) is int and 0<w and 0<h and
            w*h<=MAX_PLAN_CELLS and len(raster.pixels)==w*h and
            math.isfinite(r) and .001<=r<=10):
        raise ValueError("Неподдерживаемые размер или разрешение карты")


def point_in_raster(p,w,h):
    return (len(p)==2 and all(type(v) is int for v in p) and
            0<=p[0]<w and 0<=p[1]<h)


def _cross(a,b,c):
    return (b[0]-a[0])*(c[1]-a[1])-(b[1]-a[1])*(c[0]-a[0])


def _intersects(a,b,c,d):
    def on(p,q,r):
        return _cross(p,q,r)==0 and all(min(x,y)<=z<=max(x,y) for x,y,z in zip(p,q,r))
    ab_c,ab_d,cd_a,cd_b = _cross(a,b,c),_cross(a,b,d),_cross(c,d,a),_cross(c,d,b)
    return ((ab_c*ab_d<0 and cd_a*cd_b<0) or on(a,b,c) or on(a,b,d) or on(c,d,a) or on(c,d,b))


def validate_polygon(vertices,w,h):
    pts=tuple(tuple(p) for p in vertices)
    if not 3<=len(pts)<=MAX_VERTICES or any(not point_in_raster(p,w,h) for p in pts) or len(set(pts))!=len(pts):
        raise ValueError("Полигон: 3–24 различные вершины внутри растра")
    n=len(pts)
    if sum(a[0]*b[1]-a[1]*b[0] for a,b in zip(pts,pts[1:]+pts[:1]))==0:
        raise ValueError("Полигон нулевой площади")
    for i in range(n):
        a,b,c=pts[i-1],pts[i],pts[(i+1)%n]
        if _cross(a,b,c)==0 and (a[0]-b[0])*(c[0]-b[0])+(a[1]-b[1])*(c[1]-b[1])>0:
            raise ValueError("Перекрывающиеся стороны полигона")
        for j in range(i+2,n):
            if i==0 and j==n-1:
                continue
            if _intersects(b,c,pts[j],pts[(j+1)%n]):
                raise ValueError("Самопересечение полигона")
    return pts


def polygon_masks(vertices,w,h):
    """Cell centers inside, and a conservative band covering all boundary cells.

    Any cell touching an edge has its center at most sqrt(0.5) cells away.
    The band intentionally overblocks at corners; it cannot erase hazards.
    """
    pts=validate_polygon(vertices,w,h)
    y,x=np.ogrid[:h,:w]
    inside=np.zeros((h,w),dtype=bool)
    band=np.zeros_like(inside)
    for (ax,ay),(bx,by) in zip(pts,pts[1:]+pts[:1]):
        dx,dy=bx-ax,by-ay
        if dy:
            inside ^= ((ay>y)!=(by>y)) & (x<ax+(y-ay)*dx/dy)
        t=np.clip(((x-ax)*dx+(y-ay)*dy)/(dx*dx+dy*dy),0.,1.)
        band |= ((x-ax-t*dx)**2+(y-ay-t*dy)**2 <= .500000001)
    return inside & ~band, inside | band


def zone_masks(raster, allowed=(), forbidden=()):
    validate_raster(raster)
    w,h=raster.width,raster.height
    if len(allowed)>MAX_ZONES or len(forbidden)>MAX_ZONES:
        raise ValueError("Слишком много зон")
    permitted=np.full((h,w),not bool(allowed),dtype=bool)
    blocked=np.zeros((h,w),dtype=bool)
    for polygon in allowed:
        permitted |= polygon_masks(polygon,w,h)[0]
    for polygon in forbidden:
        blocked |= polygon_masks(polygon,w,h)[1]
    return permitted,blocked


def footprint_mask(raster, permitted, blocked):
    w,h,r=raster.width,raster.height,raster.resolution
    radius=math.ceil((math.hypot(AGV_LENGTH_M,AGV_WIDTH_M)/2+PREVIEW_BUFFER_M)/r+.5)
    free=(np.frombuffer(raster.pixels,dtype=np.uint8).reshape(h,w)==255) & permitted & ~blocked
    result=np.zeros((h,w),dtype=bool)
    k=2*radius+1
    if k<=min(w,h):
        integral=np.pad(free.astype(np.int32),((1,0),(1,0))).cumsum(0).cumsum(1)
        sums=integral[k:,k:]-integral[:-k,k:]-integral[k:,:-k]+integral[:-k,:-k]
        result[radius:h-radius,radius:w-radius]=sums==k*k
    return result,radius


def _astar(mask,start,goal,budget):
    h,w=mask.shape
    src=start[1]*w+start[0]; dst=goal[1]*w+goal[0]
    allowed=mask.ravel()
    dist=np.full(w*h,-1,dtype=np.int32)
    parent=np.full(w*h,-1,dtype=np.int32)
    def heuristic(i):
        return abs(i%w-goal[0])+abs(i//w-goal[1])
    dist[src]=0
    q=[(heuristic(src),0,src)]
    expanded=0
    while q:
        _,g,i=heapq.heappop(q)
        if g!=dist[i]:
            continue
        if i==dst:
            path=[goal]
            while i!=src:
                i=int(parent[i]);path.append((i%w,i//w))
            return tuple(reversed(path)),expanded,"complete"
        if expanded>=budget:
            return (),expanded,"budget"
        expanded+=1
        x,y=i%w,i//w
        for j in (i-1 if x else -1,i+1 if x+1<w else -1,i-w if y else -1,i+w if y+1<h else -1):
            if j>=0 and allowed[j] and (dist[j]<0 or g+1<dist[j]):
                dist[j]=g+1;parent[j]=i
                heapq.heappush(q,(g+1+heuristic(j),g+1,j))
    return (),expanded,"unreachable"


def plan_guided(raster, start, goals, allowed=(), forbidden=()):
    validate_raster(raster)
    w,h=raster.width,raster.height
    goals=tuple(goals)
    if not point_in_raster(start,w,h) or not 1<=len(goals)<=MAX_GOALS or any(not point_in_raster(g,w,h) for g in goals):
        raise ValueError("Укажите старт и 1–20 целей внутри снимка")
    permitted,blocked=zone_masks(raster,allowed,forbidden)
    mask,radius=footprint_mask(raster,permitted,blocked)
    path=[];reached=0;budget=MAX_EXPANSIONS;candidate_cells=int(mask.sum())
    def result(status):
        return GuidedPlan(tuple(path),reached,status,radius,max(0,len(path)-1)*raster.resolution,candidate_cells)
    if not mask[start[1],start[0]]:
        return result("start_blocked")
    path.append(tuple(start))
    current=tuple(start)
    for goal in goals:
        goal=tuple(goal)
        if not mask[goal[1],goal[0]]:
            return result("goal_blocked")
        segment,used,status=_astar(mask,current,goal,budget)
        budget-=used
        if status!="complete":
            return result(status)
        path.extend(segment[1:]);reached+=1;current=goal
    return result("complete")


def draft_document(raster,source,start,goals,allowed,forbidden):
    """Image-local proposal only, not a route file accepted by a controller."""
    validate_raster(raster)
    return {"schema":"kuka-guided-mapping-draft-v1","draft":True,"registered":False,
            "navigation_enabled":False,"source":source,
            "raster":{"width":raster.width,"height":raster.height,"resolution":raster.resolution,
                      "pixel_sha256":sha256(raster.pixels).hexdigest()},
            "coordinate_system":"image pixel centers, col/row, unregistered",
            "start":start,"goals":goals,"allowed_polygons":allowed,"forbidden_polygons":forbidden}
