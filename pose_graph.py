"""Bounded SE(2) pose graph for offline refinement of an incremental map."""
from dataclasses import dataclass
import math
import numpy as np
from icp_review import align, apply, _geometry

MAX_NODES=240
MAX_OBSERVATIONS=1800
MAX_LOOPS=20


def wrap(a):
    return math.atan2(math.sin(a),math.cos(a))


def relative(a,b):
    return np.r_[apply(np.asarray(b[:2])-a[:2],-a[2],(0.,0.)),wrap(b[2]-a[2])]


def compose(a,b):
    return np.r_[apply(b[:2],a[2],a[:2]),wrap(a[2]+b[2])]


@dataclass(frozen=True)
class Edge:
    i: int
    j: int
    measurement: np.ndarray
    loop: bool=False


def residual(p,e):
    r=relative(p[e.i],p[e.j])-e.measurement
    r[2]=wrap(r[2])
    return r


def weights(e):
    return np.array([1.,1.,1.5])*(2.5 if e.loop else 1.)


def objective(p,edges):
    return sum(float(np.linalg.norm(residual(p,e)*weights(e))**2) for e in edges)


def optimize(poses,edges):
    """Damped Gauss-Newton, first vertex fixed. Return None on failure."""
    original=np.asarray(poses,dtype=float)
    if not 2<=len(original)<=MAX_NODES or not np.isfinite(original).all(): return None
    if not edges or not all(0<=e.i<e.j<len(original) and np.isfinite(e.measurement).all() for e in edges): return None
    p=original.copy(); n=3*(len(p)-1); initial=objective(p,edges)
    if not math.isfinite(initial): return None
    for _ in range(10):
        h=np.eye(n)*1e-6; g=np.zeros(n)
        for e in edges:
            a=p[e.i]; q=relative(a,p[e.j]); c,s=math.cos(a[2]),math.sin(a[2])
            ji=np.array([[-c,-s,q[1]],[s,-c,-q[0]],[0.,0.,-1.]])
            jj=np.array([[c,s,0.],[-s,c,0.],[0.,0.,1.]])
            w=weights(e); r=residual(p,e)*w
            blocks=[(slice(3*(idx-1),3*idx),mat*w[:,None]) for idx,mat in ((e.i,ji),(e.j,jj)) if idx]
            for i,a in blocks:
                g[i]+=a.T@r
                for j,b in blocks: h[i,j]+=a.T@b
        try: step=np.linalg.solve(h,-g).reshape(-1,3)
        except np.linalg.LinAlgError: return None
        if not np.isfinite(step).all(): return None
        if np.max(np.abs(step))<1e-7: break
        old=objective(p,edges)
        for alpha in (1.,.5,.25,.125):
            trial=p.copy(); trial[1:]+=alpha*step
            trial[1:,2]=[wrap(a) for a in trial[1:,2]]
            if objective(trial,edges)<=old+1e-12:
                p=trial; break
        else: return None
    if objective(p,edges)>initial+1e-10: return None
    # Reject unreasonable deformation or unresolved loop residuals.
    if np.max(np.linalg.norm(p[:,:2]-original[:,:2],axis=1))>.5: return None
    if max(abs(wrap(a-b)) for a,b in zip(p[:,2],original[:,2]))>.20: return None
    for e in edges:
        r=residual(p,e)
        if e.loop and (np.linalg.norm(r[:2])>.08 or abs(r[2])>.06): return None
        if not e.loop and (np.linalg.norm(r[:2])>.12 or abs(r[2])>.10): return None
    return p


def overlap(a,b):
    d=np.sum((a[:,None,:]-b[None,:,:])**2,axis=2)
    return min(np.mean(d.min(axis=0)<=.12**2),np.mean(d.min(axis=1)<=.12**2))


def match_loop(reference,current,guess):
    if not _geometry(reference) or not _geometry(current): return None
    source=apply(current,guess[2],guess[:2]); m=align(source,reference,guess[:2])
    if m is None: return None
    da,ds,rms=m
    measurement=np.r_[guess[:2]+ds,wrap(guess[2]+da)]
    moved=apply(current,measurement[2],measurement[:2])
    if rms>.045 or overlap(reference,moved)<.65: return None
    # Reverse match must agree with the forward result, not just one-way hits.
    inverse=relative(measurement,(0.,0.,0.))
    back=align(apply(reference,inverse[2],inverse[:2]),current,inverse[:2])
    if back is None: return None
    ba,bs,br=back
    consistency=compose(measurement,np.r_[inverse[:2]+bs,wrap(inverse[2]+ba)])
    if br>.045 or np.linalg.norm(consistency[:2])>.05 or abs(consistency[2])>.035: return None
    return measurement,rms


class PoseGraph:
    def __init__(self):
        self.poses=[]; self.points=[]; self.distance=[]; self.edges=[]; self.observations=[]
        self.last_attempt=-100; self.last_loop=-100; self.attempts=0; self.loops=0; self.truncated=False

    def record(self,pose,beams):
        if self.truncated: return
        if len(self.observations)>=MAX_OBSERVATIONS:
            self.truncated=True; return
        pose=np.asarray(pose,dtype=float)
        if not self.poses or np.linalg.norm(pose[:2]-self.poses[-1][:2])>=.18 or abs(wrap(pose[2]-self.poses[-1][2]))>=.12:
            if len(self.poses)>=MAX_NODES:
                self.truncated=True; return
            i=len(self.poses)
            if i:
                self.edges.append(Edge(i-1,i,relative(self.poses[-1],pose)))
                self.distance.append(self.distance[-1]+float(np.linalg.norm(pose[:2]-self.poses[-1][:2])))
            else: self.distance.append(0.)
            self.poses.append(pose.copy()); self.points.append(beams[:,1,:].copy())
            # Detect before optimization, with bounded search and no immediate map mutation.
            if i-self.last_attempt>=1 and i-self.last_loop>=8 and self.loops<MAX_LOOPS:
                candidates=[j for j in range(i-7) if self.distance[i]-self.distance[j]>=2.0
                            and np.linalg.norm(pose[:2]-self.poses[j][:2])<=.5
                            and abs(wrap(pose[2]-self.poses[j][2]))<=.25]
                if candidates:
                    self.last_attempt=i; self.attempts+=1
                    candidates.sort(key=lambda j: np.linalg.norm(pose[:2]-self.poses[j][:2]))
                    matches=[]
                    for j in candidates[:4]:
                        result=match_loop(self.points[j],self.points[i],relative(self.poses[j],pose))
                        if result is not None:
                            z,rms=result; matches.append((rms,j,z,compose(self.poses[j],z)))
                    if matches:
                        matches.sort(key=lambda m:m[0]); _,j,z,target=matches[0]
                        if all(np.linalg.norm(other[:2]-target[:2])<=.10 and abs(wrap(other[2]-target[2]))<=.06 for _,_,_,other in matches):
                            self.edges.append(Edge(j,i,z,True)); self.loops+=1; self.last_loop=i
        self.observations.append((len(self.poses)-1,relative(self.poses[-1],pose),beams.copy()))

    def refine(self):
        if self.truncated or not self.loops: return None
        return optimize(self.poses,self.edges)
