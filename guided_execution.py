"""Goal-directed execution in a synthetic world only. No robot transport."""
from collections import deque
import math
import numpy as np

from auto_mapping import scenario, Raster, ray_cells
from guided_mapping import (plan_guided, zone_masks, footprint_mask,
                            point_in_raster, MAX_GOALS)

MAX_STEPS = 3000


def closer_route(mask,start,goal):
    """Shortest route to a reachable cell strictly closer to the chosen goal.

    No frontier selection and no motion in unknown cells. If no such cell
    exists, the goal stays pending. This local heuristic is not complete.
    """
    h,w=mask.shape
    src=start[1]*w+start[0]
    if not mask[start[1],start[0]]:
        return ()
    def distance(i):
        return abs(i%w-goal[0])+abs(i//w-goal[1])
    parent=np.full(w*h,-1,dtype=np.int32)
    parent[src]=src
    q=deque([src]);best=src
    flat=mask.ravel()
    while q:
        i=q.popleft()
        if distance(i)<distance(best):
            best=i
        x,y=i%w,i//w
        for j in (i-1 if x else -1,i+1 if x+1<w else -1,i-w if y else -1,i+w if y+1<h else -1):
            if j>=0 and flat[j] and parent[j]<0:
                parent[j]=i;q.append(j)
    if best==src:
        return ()
    out=[(best%w,best//w)]
    while best!=src:
        best=int(parent[best]);out.append((best%w,best//w))
    return tuple(reversed(out))


class GuidedSimulation:
    def __init__(self):
        self.truth,self.position=scenario()
        self.observed=bytearray([128])*len(self.truth.pixels)
        self.trace=deque([self.position],maxlen=4000)
        self.goals=()
        self.allowed=self.forbidden=()
        self.reached=0
        self.steps=0
        self.status="ready"
        self.distance_m=0.
        self.scan()

    def raster(self):
        return Raster(self.truth.width,self.truth.height,self.truth.resolution,bytes(self.observed))

    def scan(self):
        """Idealized synthetic 360-degree ray observations; never live data."""
        w,h=self.truth.width,self.truth.height
        x,y=self.position
        count=0
        for deg in range(360):
            a=math.radians(deg)
            goal=(x+round(22*math.cos(a)),y+round(22*math.sin(a)))
            for xx,yy in ray_cells(self.position,goal):
                if not (0<=xx<w and 0<=yy<h):
                    break
                i=yy*w+xx
                value=self.truth.pixels[i]
                if self.observed[i]==128:
                    self.observed[i]=value;count+=1
                if value==0:
                    break
        return count

    @property
    def observed_percent(self):
        return 100*(len(self.observed)-self.observed.count(128))/len(self.observed)

    def set_task(self,goals,allowed=(),forbidden=()):
        goals=tuple(tuple(p) for p in goals)
        w,h=self.truth.width,self.truth.height
        if not 1<=len(goals)<=MAX_GOALS or any(not point_in_raster(p,w,h) for p in goals):
            raise ValueError("Укажите 1–20 целей")
        # Validate polygons before accepting the task.
        allowed=tuple(tuple(tuple(p) for p in poly) for poly in allowed)
        forbidden=tuple(tuple(tuple(p) for p in poly) for poly in forbidden)
        self.permitted,self.blocked=zone_masks(self.raster(),allowed,forbidden)
        self.goals,self.allowed,self.forbidden=goals,allowed,forbidden
        self.reached=0;self.status="running"
        self._visited=set()
        self.steps=0

    def step(self):
        if self.status!="running":
            return
        if self.steps>=MAX_STEPS:
            self.status="limit";return
        r=self.raster()
        mask,_=footprint_mask(r,self.permitted,self.blocked)
        x,y=self.position
        if not mask[y,x]:
            self.status="start_blocked";return
        while self.reached<len(self.goals) and self.position==self.goals[self.reached]:
            self.reached+=1
        if self.reached==len(self.goals):
            self.status="complete";return
        key=(self.position,self.reached,self.observed.count(128))
        if key in self._visited:
            self.status="pending";return
        self._visited.add(key)
        goal=self.goals[self.reached]
        gx,gy=goal
        # A known obstacle or excluded goal cannot become a speculative target.
        if r.pixels[gy*r.width+gx]==0 or not self.permitted[gy,gx] or self.blocked[gy,gx]:
            self.status="goal_blocked";return
        p=plan_guided(r,self.position,(goal,),self.allowed,self.forbidden)
        route=p.path if p.complete else closer_route(mask,self.position,goal)
        if len(route)<2:
            self.status="pending";return
        nxt=route[1]
        if abs(nxt[0]-x)+abs(nxt[1]-y)!=1 or not mask[nxt[1],nxt[0]]:
            self.status="invalid";return
        # Independent simulation invariant. Never used to choose a route.
        actual,_=footprint_mask(self.truth,self.permitted,self.blocked)
        if not actual[nxt[1],nxt[0]]:
            self.status="invalid";return
        self.position=nxt;self.trace.append(nxt);self.steps+=1
        self.distance_m+=r.resolution
        self.scan()
        # A new observation invalidates the previous route; replan next tick.
        while self.reached<len(self.goals) and self.position==self.goals[self.reached]:
            self.reached+=1
        if self.reached==len(self.goals):
            self.status="complete"
