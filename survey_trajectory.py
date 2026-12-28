"""Presentation-only segmentation of a SE(2) path; never generates motion."""
from dataclasses import dataclass
import math


@dataclass(frozen=True)
class Segment:
    kind: str  # forward, reverse, left, right
    first: int
    last: int
    length_cells: float=0.
    angle_rad: float=0.


def segments(poses):
    """Group consecutive primitives without dropping any intermediate pose."""
    result=[]
    for i,(a,b) in enumerate(zip(poses,poses[1:])):
        x,y,yaw=a; u,v,z=b
        dx,dy=u-x,v-y
        distance=math.hypot(dx,dy)
        delta=(z-yaw+math.pi)%math.tau-math.pi
        if not distance:
            if abs(delta)<1e-8: continue
            kind='left' if delta>0 else 'right'
        else:
            along=dx*math.cos(yaw)-dy*math.sin(yaw)
            lateral=-dx*math.sin(yaw)-dy*math.cos(yaw)
            if abs(delta)>1e-8 or abs(lateral)>1e-7*distance or abs(along)<1e-8:
                raise ValueError('Некорректный примитив траектории')
            kind='forward' if along>0 else 'reverse'
        if result and result[-1].kind==kind and result[-1].last==i:
            prev=result[-1]
            result[-1]=Segment(kind,prev.first,i+1,prev.length_cells+distance,prev.angle_rad+delta)
        else:
            result.append(Segment(kind,i,i+1,distance,delta))
    return tuple(result)


def route_stats(parts,resolution):
    return (sum(s.length_cells for s in parts if s.kind=='forward')*resolution,
            sum(s.length_cells for s in parts if s.kind=='reverse')*resolution,
            math.degrees(sum(abs(s.angle_rad) for s in parts if s.kind in ('left','right'))))


def arrow_samples(points,spacing=42.,margin=9.):
    """Screen-space arrow tips along a polyline, leaving room at either end."""
    if spacing<=0 or margin<0: raise ValueError('Invalid arrow spacing')
    edges=[]; total=0.
    for a,b in zip(points,points[1:]):
        dx,dy=b[0]-a[0],b[1]-a[1]; d=math.hypot(dx,dy)
        if d:
            edges.append((total,total+d,a,dx/d,dy/d)); total+=d
    if total<2*margin: return ()
    count=max(1,int((total-2*margin)//spacing)+1)
    targets=[total/2] if count==1 else [margin+i*(total-2*margin)/(count-1) for i in range(count)]
    result=[]; j=0
    for target in targets:
        while j<len(edges)-1 and target>edges[j][1]: j+=1
        start,_,a,ux,uy=edges[j]
        result.append((a[0]+(target-start)*ux,a[1]+(target-start)*uy,ux,uy))
    return tuple(result)


@dataclass(frozen=True)
class Frame:
    pose: tuple
    segment: int
    progress: float
    finished: bool


class Playback:
    """Visual timeline in arbitrary display time; no hardware speed or commands."""
    def __init__(self,poses,resolution):
        from bisect import bisect_right
        if not poses or not math.isfinite(resolution) or resolution<=0:
            raise ValueError('Некорректная траектория')
        self.poses=tuple(poses)
        self.parts=segments(self.poses)
        self.times=[0.]
        # Rates here are solely for animation pacing.
        for a,b in zip(self.poses,self.poses[1:]):
            distance=math.hypot(b[0]-a[0],b[1]-a[1])*resolution
            angle=abs((b[2]-a[2]+math.pi)%math.tau-math.pi)
            self.times.append(self.times[-1]+max(.04,distance/.45,angle/(math.pi/2)))
        self.duration=self.times[-1]
        self._bisect=bisect_right

    def at(self,elapsed):
        elapsed=max(0.,elapsed)
        if elapsed<=0:
            return Frame(self.poses[0],0,0.,self.duration==0)
        if elapsed>=self.duration:
            return Frame(self.poses[-1],len(self.poses)-1,1.,True)
        i=self._bisect(self.times,elapsed)-1
        a,b=self.poses[i:i+2]
        t=(elapsed-self.times[i])/(self.times[i+1]-self.times[i])
        delta=(b[2]-a[2]+math.pi)%math.tau-math.pi
        return Frame((a[0]+(b[0]-a[0])*t,a[1]+(b[1]-a[1])*t,a[2]+delta*t),
                     i,elapsed/self.duration,False)

def same_pose(a,b):
    return a[:2]==b[:2] and abs((a[2]-b[2]+math.pi)%math.tau-math.pi)<1e-8


class DockPreview:
    """Offline mission: an unknown dock departure is never a motion primitive."""
    def __init__(self,recorded_pose,poses,resolution):
        if len(recorded_pose)!=3 or not all(math.isfinite(v) for v in recorded_pose):
            raise ValueError('Некорректная поза зарядки')
        self.recorded_pose=tuple(recorded_pose)
        self.playback=Playback(poses,resolution)
        self.waiting=not same_pose(self.recorded_pose,self.playback.poses[0])

    def at(self,elapsed):
        if self.waiting:
            return Frame(self.recorded_pose,0,0.,False)
        return self.playback.at(elapsed)

    def handoff(self):
        if not self.waiting:
            raise ValueError('Нет ожидающего условного перехода')
        self.waiting=False
        return self.at(0)


class Itinerary:
    """Completed virtual legs on one immutable raster and zone configuration."""
    def __init__(self):
        self.legs=[]
        self.dock_gap=False

    @property
    def excluded(self):
        return frozenset(c.cluster for c in self.legs)

    @property
    def pose(self):
        return self.legs[-1].poses[-1] if self.legs else None

    def append(self,candidate,frame,*,dock_gap=False):
        if (not candidate.poses or frame is None or not frame.finished
                or not same_pose(frame.pose,candidate.poses[-1])
                or candidate.cluster in self.excluded
                or (self.pose is not None and not same_pose(self.pose,candidate.poses[0]))):
            raise ValueError('Этап не завершён или не соединён с предыдущим')
        if not self.legs:
            self.dock_gap=bool(dock_gap)
        self.legs.append(candidate)

    def totals(self,resolution):
        return tuple(sum(values) for values in zip((0.,0.,0.),*
                     (route_stats(segments(c.poses),resolution) for c in self.legs)))
