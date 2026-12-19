"""Read-only kinematic visualization from reported ROS feedback; never sends commands."""
import math
from collections import deque

MAX_GAP = .35
STALE = .8


def number(value):
    if type(value) not in (float,int):
        return None
    try:
        value=float(value)
        return value if math.isfinite(value) else None
    except (ValueError,OverflowError):
        return None


class MotionShadow:
    def __init__(self):
        self.reset()

    def reset(self):
        self.pose=(0.,0.,0.)
        self.path=deque([(0.,0.)],maxlen=1500)
        self.previous=None
        self.latest=None
        self.received=None
        self.breaks=0

    def disconnect(self):
        self.previous=None
        self.latest=None
        self.received=None
        self.path.append(None)

    def observe(self,data,received,sample_time,sequence):
        """Use robot-side monotonic intervals; never extrapolate between GUI frames."""
        v,w=number(data.get('fused_v')),number(data.get('fused_w'))
        self.latest=data
        self.received=received
        stamp=number(sample_time)
        if v is None or w is None or abs(v)>100 or abs(w)>100 or stamp is None or type(sequence) is not int or sequence<1:
            self.previous=None
            self.path.append(None)
            return
        prev=self.previous
        self.previous=(stamp,sequence,v,w)
        if prev is None:
            self.path.append(self.pose[:2])
            return
        t,seq,pv,pw=prev
        dt=stamp-t
        if not 0<dt<=MAX_GAP or sequence!=seq+1:
            self.breaks+=1
            self.path.extend([None,self.pose[:2]])
            return
        vx=(pv+v)/2.; wz=(pw+w)/2.
        x,y,a=self.pose
        mid=a+wz*dt/2.
        self.pose=(x+vx*math.cos(mid)*dt,y+vx*math.sin(mid)*dt,(a+wz*dt+math.pi)%(2*math.pi)-math.pi)
        if self.path[-1] is None or math.hypot(self.pose[0]-self.path[-1][0],self.pose[1]-self.path[-1][1])>=.001:
            self.path.append(self.pose[:2])

    def fresh(self,now):
        return self.received is not None and 0<=now-self.received<=STALE

    def velocities(self,now):
        if not self.fresh(now) or self.latest is None:
            return None,None
        v,w=number(self.latest.get('fused_v')),number(self.latest.get('fused_w'))
        return (v,w) if v is not None and w is not None and abs(v)<=100 and abs(w)<=100 else (None,None)

    def mapped_pose(self,now):
        if not self.fresh(now) or self.latest is None or self.latest.get('localizer_normal') is not True:
            return None
        result=tuple(number(self.latest.get(k)) for k in ('agv_x','agv_y','agv_h'))
        return result if all(x is not None and abs(x)<1e7 for x in result) else None

    def segments(self):
        result=[]; segment=[]
        for point in self.path:
            if point is None:
                if len(segment)>1: result.append(segment)
                segment=[]
            else:
                segment.append(point)
        if len(segment)>1: result.append(segment)
        return result
