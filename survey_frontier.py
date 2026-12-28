"""Frozen SLAM frontier preview, with no controller or live localization I/O."""
from collections import deque
from dataclasses import dataclass
import math
import numpy as np
from auto_mapping import Raster
from exploration import MAX_PLAN_CELLS
from guided_mapping import footprint_mask, _astar, MAX_EXPANSIONS, validate_raster
from live_slam import raster, RESOLUTION, cell
from survey_zones import checked_mask

MAX_CANDIDATES=6
MIN_FRONTIER_M=.30
SUPPORT_RADIUS_M=.10


@dataclass(frozen=True)
class Candidate:
    cluster: int
    goal: tuple
    path: tuple
    length_m: float
    frontier_m: float
    poses: tuple=()  # (pixel x, pixel y, world yaw in radians)
    turns: int=0
    priority: bool=False
    gain_cells: int=0


@dataclass(frozen=True)
class Report:
    clusters: tuple
    candidates: tuple
    radius_cells: int
    status: str
    reachable_cells: int=0
    thin_rejected: int=0
    planner: str="A*"
    expanded: int=0


def frozen_raster(snapshot):
    image,origin=raster(snapshot['occupancy'])
    h,w=image.shape
    if (w+2)*(h+2)>MAX_PLAN_CELLS:
        raise ValueError('Карта превышает лимит планирования 250 000 пикселей; нужен меньший фрагмент')
    image=np.pad(image,1,constant_values=128)
    model=Raster(w+2,h+2,RESOLUTION,image.tobytes())
    origin=(origin[0]-RESOLUTION,origin[1]-RESOLUTION)
    trail=snapshot.get('slam_trail',())
    start=None
    if trail:
        x,y=cell(*trail[-1][:2]); ox,oy=(round(v/RESOLUTION) for v in origin)
        point=(x-ox,model.height-1-(y-oy))
        if inside(point,model.width,model.height): start=point
    return model,origin,start


def inside(point,w,h):
    return point is not None and len(point)==2 and all(type(v) is int for v in point) and 0<=point[0]<w and 0<=point[1]<h


def neighbors(i,w,h):
    x,y=i%w,i//w
    if x: yield i-1
    if x+1<w: yield i+1
    if y: yield i-w
    if y+1<h: yield i+w


def supported_boundary(free,adjacent,res):
    """Local 2-D support: exclude ray-like stripes from frontier seeds only."""
    radius=max(1,math.ceil(SUPPORT_RADIUS_M/res-1e-9))
    k=2*radius+1
    padded=np.pad(free.astype(np.int32),radius)
    integral=np.pad(padded,((1,0),(1,0))).cumsum(0).cumsum(1)
    counts=integral[k:,k:]-integral[:-k,k:]-integral[k:,:-k]+integral[:-k,:-k]
    raw=free&adjacent
    supported=raw&(counts>=math.ceil(k*k*.44))
    return supported,int(raw.sum()-supported.sum())


def frontier_data(model,forbidden=None,priority=None):
    validate_raster(model)
    w,h,res=model.width,model.height,model.resolution
    pixels=np.frombuffer(model.pixels,dtype=np.uint8).reshape(h,w)
    forbidden=checked_mask(forbidden,pixels.shape)
    unknown=(pixels==128)&~forbidden; free=(pixels==255)&~forbidden
    adjacent=np.zeros_like(free)
    adjacent[:-1,:]|=unknown[1:,:]; adjacent[1:,:]|=unknown[:-1,:]
    adjacent[:,:-1]|=unknown[:,1:]; adjacent[:,1:]|=unknown[:,:-1]
    supported,thin_rejected=supported_boundary(free,adjacent,res)
    priority=checked_mask(priority,pixels.shape)&~forbidden
    priority_unknown=priority&unknown
    priority_edge=priority.copy()
    priority_edge[:-1,:]|=priority_unknown[1:,:]; priority_edge[1:,:]|=priority_unknown[:-1,:]
    priority_edge[:,:-1]|=priority_unknown[:,1:]; priority_edge[:,1:]|=priority_unknown[:,:-1]
    priority_edge=priority_edge.ravel()
    boundary=supported.ravel(); labels=np.full(w*h,-1,dtype=np.int32)
    clusters=[]; queue=deque(); minimum=max(2,math.ceil(MIN_FRONTIER_M/res))
    for i in np.flatnonzero(boundary):
        i=int(i)
        if labels[i]!=-1: continue
        labels[i]=-2; queue.append(i); group=[]
        while queue:
            j=queue.popleft(); group.append(j)
            # Eight-connected boundary grouping; travel itself is four-connected.
            x,y=j%w,j//w
            for yy in range(max(y-1,0),min(y+2,h)):
                for xx in range(max(x-1,0),min(x+2,w)):
                    k=yy*w+xx
                    if boundary[k] and labels[k]==-1 and priority_edge[k]==priority_edge[i]:
                        labels[k]=-2; queue.append(k)
        if len(group)>=minimum:
            idx=len(clusters); labels[group]=idx; clusters.append(tuple((k%w,k//w) for k in group))
    clusters=tuple(clusters)
    return free,labels,clusters,thin_rejected


def frontier_distance(free,labels,horizon):
    h,w=free.shape
    queue=deque()
    # Multi-source distance to nearest frontier, measured only through observed free cells.
    distance=np.full(w*h,-1,dtype=np.int32); owner=np.full(w*h,-1,dtype=np.int32)
    for i in np.flatnonzero(labels>=0):
        i=int(i); distance[i]=0; owner[i]=labels[i]; queue.append(i)
    free=free.ravel()
    while queue:
        i=queue.popleft()
        if distance[i]>=horizon: continue
        for j in neighbors(i,w,h):
            if free[j] and distance[j]<0:
                distance[j]=distance[i]+1; owner[j]=owner[i]; queue.append(j)
    return distance,owner


def plan(model,start):
    w,h,res=model.width,model.height,model.resolution
    free,labels,clusters,thin_rejected=frontier_data(model)
    mask,radius=footprint_mask(model,np.ones_like(free),np.zeros_like(free))
    def result(status,candidates=(),reachable=0): return Report(clusters,tuple(candidates),radius,status,reachable,thin_rejected)
    if not clusters: return result('Нет достоверных границ исследования')
    if not inside(start,w,h) or not mask[start[1],start[0]]:
        return result('Старт не помещается в наблюдавшееся свободным пространство')
    distance,owner=frontier_distance(free,labels,2*radius+math.ceil(.5/res))
    queue=deque()
    # Reachability traversal; one candidate per cluster, closest to boundary then shortest trip.
    allowed=mask.ravel(); src=start[1]*w+start[0]; travel=np.full(w*h,-1,dtype=np.int32)
    travel[src]=0; queue.append(src); best={}; reached=0
    while queue:
        i=queue.popleft(); reached+=1; tag=int(owner[i])
        if tag>=0:
            key=(int(distance[i]),int(travel[i]),i)
            if tag not in best or key<best[tag]: best[tag]=key
        for j in neighbors(i,w,h):
            if allowed[j] and travel[j]<0:
                travel[j]=travel[i]+1; queue.append(j)
    if not best: return result('Нет достижимых точек исследования',reachable=reached)
    ranked=sorted(best.items(),key=lambda item:(-len(clusters[item[0]])/(1+res*item[1][1]),item[1]))
    paths=[]; budget=MAX_EXPANSIONS
    for tag,(_,_,i) in ranked[:MAX_CANDIDATES]:
        goal=(i%w,i//w)
        path,used,status=_astar(mask,start,goal,budget); budget-=used
        if status=='complete':
            paths.append(Candidate(tag,goal,path,(len(path)-1)*res,len(clusters[tag])*res))
        if budget<=0: break
    return result('Маршруты для симуляции' if paths else 'Лимит поиска маршрутов',paths,reached)
