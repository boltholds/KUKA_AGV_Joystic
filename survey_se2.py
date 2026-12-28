"""Bounded, offline SE(2) lattice preview. No controller, map write or scan synthesis."""
import heapq
import math
import numpy as np
from exploration import PREVIEW_BUFFER_M
from map_view import AGV_LENGTH_M, AGV_WIDTH_M
from survey_zones import checked_mask, frontier_metrics
from survey_frontier import (Candidate, Report, MAX_CANDIDATES, frontier_data,
                             frontier_distance, inside)

HEADINGS=8
ANGLE=math.tau/HEADINGS
DIRECTIONS=((1,0),(1,-1),(0,-1),(-1,-1),(-1,0),(-1,1),(0,1),(1,1))
MAX_STATES=150_000
A=AGV_LENGTH_M/2+PREVIEW_BUFFER_M
B=AGV_WIDTH_M/2+PREVIEW_BUFFER_M
R=math.hypot(A,B)


def heading_index(yaw):
    if not math.isfinite(yaw): raise ValueError('Некорректный угол старта')
    return int(round(yaw/ANGLE))%HEADINGS


def footprint(free,res,yaw,extra=0.):
    """Erode known-free cells by conservative rectangle/cell intersection.

    A blocked cell centre within half a cell diagonal of rectangle is excluded.
    The enlarged local-axis rectangle is an overapproximation of that condition.
    Out-of-map cells are always blocked.
    """
    h,w=free.shape
    a,b=(A+extra)/res+math.sqrt(.5),(B+extra)/res+math.sqrt(.5)
    radius=math.ceil(math.hypot(a,b))
    # Avoid huge kernels on tiny or fine-resolution maps.
    if min(h,w)<2*min(a,b)-1: return np.zeros_like(free)
    radius=min(radius,max(h,w))
    c,s=math.cos(yaw),math.sin(yaw)
    prefix=np.pad(free.astype(np.int32),((0,0),(1,0))).cumsum(1)
    result=np.ones_like(free)
    offsets=np.arange(-radius,radius+1)
    for dy in range(-radius,radius+1):
        xs=offsets[(np.abs(c*offsets-s*dy)<=a+1e-9)&
                   (np.abs(-s*offsets-c*dy)<=b+1e-9)]
        if not len(xs): continue
        lo,hi=int(xs[0]),int(xs[-1])
        x0,x1=max(0,-lo),min(w,w-hi)
        y0,y1=max(0,-dy),min(h,h-dy)
        if x1<=x0 or y1<=y0: return np.zeros_like(free)
        result[:y0]=False; result[y1:]=False
        result[:,:x0]=False; result[:,x1:]=False
        result[y0:y1,x0:x1]&=(prefix[y0+dy:y1+dy,x0+hi+1:x1+hi+1]-
                              prefix[y0+dy:y1+dy,x0+lo:x1+lo]==hi-lo+1)
        if not result.any(): break
    return result


def turn_mask(free,res,yaw,delta):
    """All intermediate angles covered by samples with angular-displacement margin."""
    count=max(1,math.ceil(abs(delta)/math.radians(7.5)))
    # Nearest sampled pose is at most half the angular step away.
    extra=R*abs(delta)/(2*count)
    allowed=np.ones_like(free)
    for i in range(count+1):
        allowed &= footprint(free,res,yaw+delta*i/count,extra)
        if not allowed.any(): break
    return allowed


def plan_se2(model,start,yaw=0.,budget=MAX_STATES,*,excluded_clusters=(),require_translation=False,
             priority=None,forbidden=None,rank_gain=False):
    excluded_clusters=frozenset(excluded_clusters)
    free,labels,clusters,thin=frontier_data(model,forbidden,priority)
    h,w=free.shape; res=model.resolution
    denied=checked_mask(forbidden,free.shape)
    preferred=checked_mask(priority,free.shape)&~denied
    unknown=(np.frombuffer(model.pixels,dtype=np.uint8).reshape(h,w)==128)&~denied
    metrics=frontier_metrics(clusters,unknown,preferred)
    k0=heading_index(yaw)
    nearest=k0*ANGLE; delta=(nearest-yaw+math.pi)%math.tau-math.pi
    def report(status,candidates=(),reached=0,expanded=0):
        return Report(clusters,tuple(candidates),0,status,reached,thin,'SE(2)',expanded)
    if not clusters: return report('Нет достоверных границ исследования')
    if not inside(start,w,h): return report('Старт вне карты')
    x,y=start
    initial=footprint(free,res,yaw)
    if not initial[y,x]:
        return report('Старт: корпус с буфером пересекает запрещённую зону, неизвестное или занятое пространство')
    if abs(delta)>1e-8 and not turn_mask(free,res,yaw,delta)[y,x]:
        return report('Старт: не помещается начальный разворот до сетки углов')
    # Symmetric rectangle: opposite headings share collision masks.
    masks=[footprint(free,res,k*ANGLE) for k in range(4)]
    turns=[turn_mask(free,res,k*ANGLE,ANGLE) for k in range(4)]
    if not masks[k0%4][y,x]: return report('Старт: дискретная поза заблокирована')
    distance,owner=frontier_distance(free,labels,math.ceil((2*R+.5)/res))
    n=w*h; src=k0*n+y*w+x
    costs=np.full(HEADINGS*n,np.inf)
    parents=np.full(HEADINGS*n,-1,np.int32)
    costs[src]=0.; heap=[(0.,src)]; best={}; expanded=0
    visited=np.zeros(n,dtype=bool)
    limit=max(1,min(int(budget),MAX_STATES))
    while heap and expanded<limit:
        cost,i=heapq.heappop(heap)
        if cost!=costs[i]: continue
        k,p=divmod(i,n); yy,xx=divmod(p,w)
        expanded+=1; visited[p]=True
        tag=int(owner[p])
        if tag>=0 and tag not in excluded_clusters and (not require_translation or p!=src%n):
            key=(int(distance[p]),cost,i)
            if tag not in best or key<best[tag]: best[tag]=key
        def add(j,weight):
            q=cost+weight
            if q<costs[j]:
                costs[j]=q; parents[j]=i; heapq.heappush(heap,(q,j))
        dx,dy=DIRECTIONS[k]
        for sign in (1,-1):
            nx,ny=xx+sign*dx,yy+sign*dy
            # One lattice step is parallel to the rectangle's longitudinal axis.
            # The start/end rectangles overlap; their union covers the full translation.
            if res*math.hypot(dx,dy)<=2*A and 0<=nx<w and 0<=ny<h and masks[k%4][ny,nx]:
                add(k*n+ny*w+nx,res*math.hypot(dx,dy))
        if turns[k%4][yy,xx]: add(((k+1)%HEADINGS)*n+p,R*ANGLE)
        if turns[(k-1)%4][yy,xx]: add(((k-1)%HEADINGS)*n+p,R*ANGLE)
    reached=int(visited.sum()); candidates=[]
    def rank(item):
        tag,(_,cost,_)=item
        priority_flag,gain=metrics[tag]
        # Immediate unknown neighbours are only a rough information proxy.
        reward=gain if rank_gain else len(clusters[tag])
        return (not priority_flag,-reward/(1+cost),item[1])
    for tag,(_,cost,i) in sorted(best.items(),key=rank)[:MAX_CANDIDATES]:
        poses=[]
        while i!=-1:
            k,p=divmod(i,n); yy,xx=divmod(p,w); poses.append((xx,yy,k*ANGLE))
            i=int(parents[i])
        poses.reverse()
        if abs(delta)>1e-8: poses.insert(0,(x,y,yaw))
        path=tuple(p[:2] for p in poses)
        length=sum(res*math.hypot(b[0]-a[0],b[1]-a[1]) for a,b in zip(path,path[1:]))
        rotations=sum(a[:2]==b[:2] and a[2]!=b[2] for a,b in zip(poses,poses[1:]))
        candidates.append(Candidate(tag,path[-1],path,length,len(clusters[tag])*res,tuple(poses),rotations,*metrics[tag]))
    status=('Маршруты для симуляции' if candidates else 'Нет достижимых точек исследования')
    if heap: status+=' · лимит поиска, результат неполный'
    return report(status,candidates,reached,expanded)
