"""Experimental offline scan-to-submap alignment. No robot I/O or navigation map."""
from dataclasses import dataclass
import math
from pathlib import Path
import numpy as np
from mappinglog_review import Scan
from lidar_protocol import parse_record, PREFIX, MAX_LINE, EXTRINSICS, fresh

MAX_RECORD_BYTES=64*1024*1024
MAX_SCANS=1200
MAX_POINTS=420
MAX_REF=1200
MAX_ITER=10
MAX_DIST=.20
MIN_MATCH=35

@dataclass(frozen=True)
class Result:
    scans: tuple
    accepted: int
    rejected: int
    anchors: int
    stable: int
    median_rms: object

def _rot(angle):
    c,s=math.cos(angle),math.sin(angle)
    return np.array([[c,-s],[s,c]])

def apply(points, angle, shift):
    return np.asarray(points,dtype=float) @ _rot(angle).T + shift

def _thin(points, limit):
    p=np.asarray(points,dtype=float).reshape(-1,2)
    if not np.isfinite(p).all():
        raise ValueError("Nonfinite point")
    if len(p)<=limit:
        return p
    # Uniformly preserve scan ordering and extent.
    return p[np.linspace(0,len(p)-1,limit,dtype=int)]

def _match(p, reference):
    # Both arrays are bounded. No scipy dependency or unbounded NxN matrix.
    delta=p[:,None,:]-reference[None,:,:]
    d2=np.sum(delta*delta,axis=2)
    idx=np.argmin(d2,axis=1)
    dist=d2[np.arange(len(p)),idx]
    valid=np.flatnonzero(dist<=MAX_DIST**2)
    # Trim worst 20% within the correspondence gate.
    if len(valid):
        valid=valid[np.argsort(dist[valid])[:max(1,int(len(valid)*.8))]]
    return valid,reference[idx[valid]],dist[valid]

def _geometry(p):
    if len(p)<MIN_MATCH:
        return False
    eigen=np.linalg.eigvalsh(np.cov(p.T))
    return bool(eigen[0]>.008 and eigen[0]/max(eigen[1],1e-12)>.015)

def align(source, reference, pivot):
    """Return small local rigid correction, or None if not credible."""
    p=_thin(source,MAX_POINTS)
    ref=_thin(reference,MAX_REF)
    pivot=np.asarray(pivot,dtype=float)
    if len(p)<MIN_MATCH or len(ref)<MIN_MATCH:
        return None
    v,q,d=_match(p,ref)
    required=max(MIN_MATCH,int(.40*len(p)))
    if len(v)<required or not _geometry(q):
        return None
    before=float(np.sqrt(d.mean()))
    if before<=.025:
        return 0.,np.zeros(2),before
    angle=0.; shift=np.zeros(2)
    initial_count=len(v)
    for _ in range(MAX_ITER):
        moved=apply(p-pivot,angle,shift)+pivot
        ids,target,_=_match(moved,ref)
        if len(ids)<required or not _geometry(target):
            return None
        a=moved[ids]-pivot; b=target-pivot
        ac=a.mean(axis=0); bc=b.mean(axis=0)
        u,_,vt=np.linalg.svd((a-ac).T@(b-bc))
        r=vt.T@u.T
        if np.linalg.det(r)<0:
            vt[-1]*=-1
            r=vt.T@u.T
        da=math.atan2(r[1,0],r[0,0])
        ds=bc-r@ac
        shift=r@shift+ds
        angle+=da
        if abs(angle)>.10 or np.linalg.norm(shift)>.25:
            return None
        if abs(da)<.0002 and np.linalg.norm(ds)<.0005:
            break
    moved=apply(p-pivot,angle,shift)+pivot
    ids,target,d=_match(moved,ref)
    if len(ids)<max(required,int(.9*initial_count)) or not _geometry(target):
        return None
    rms=float(np.sqrt(d.mean()))
    # Do not accept trivial, worsening or high-residual corrections.
    if rms>.075 or before-rms<.001 or rms>before*.98:
        return None
    return angle,shift,rms

def correct(scans):
    """Sequential small local corrections against the last accepted submap.

    Rejected scans retain odometry plus the previous correction, without
    contaminating the reference. No loop closure or localization certification.
    """
    scans=tuple(scans)
    if not scans or len(scans)>MAX_SCANS:
        raise ValueError("Unsupported scan count")
    result=[]; ref=[]; angle=0.; shift=np.zeros(2)
    accepted=rejected=anchors=stable=0; residuals=[]
    last_stamp=None
    groups=[]
    for scan in scans:
        if groups and 0<=scan.stamp-groups[-1][0].stamp<=.05:
            groups[-1].append(scan)
        else:
            groups.append([scan])
    for group in groups:
        stamp=group[0].stamp
        if not math.isfinite(stamp):
            raise ValueError("Nonfinite timestamp")
        if last_stamp is not None and (stamp<last_stamp or stamp-last_stamp>2.0):
            ref=[]; angle=0.; shift=np.zeros(2)
        last_stamp=stamp
        origins=np.asarray([scan.origin for scan in group],dtype=float)
        p=np.concatenate([_thin(scan.points,MAX_POINTS) for scan in group])
        if not np.isfinite(origins).all():
            raise ValueError("Nonfinite origin")
        pivot=origins.mean(axis=0)
        p0=apply(p,angle,shift); o0=apply(pivot,angle,shift)
        thin=_thin(p0,MAX_POINTS)
        if not ref:
            if len(thin)>=MIN_MATCH:
                ref=[thin]; anchors+=1
        else:
            reference=_thin(np.concatenate(ref),MAX_REF)
            match=align(thin,reference,o0)
            if match is not None:
                da,ds,rms=match
                shift=_rot(da)@(shift-o0)+o0+ds
                angle+=da
                p0=apply(p,angle,shift)
                ref=(ref+[_thin(p0,MAX_POINTS)])[-4:]
                if da==0. and not np.any(ds): stable+=1
                else: accepted+=1
                residuals.append(rms)
            else:
                rejected+=1
        for scan in group:
            data=np.asarray(scan.points,dtype=float).reshape(-1,2)
            result.append(Scan(scan.stamp,tuple(apply(scan.origin,angle,shift)),
                               tuple(map(tuple,apply(data,angle,shift)))))
    return Result(tuple(result),accepted,rejected,anchors,stable,
                  float(np.median(residuals)) if residuals else None)

def read_scanlog(path):
    """Existing LiDAR JSONL / survey keyframes with odometry and raw scans."""
    path=Path(path)
    if path.stat().st_size>MAX_RECORD_BYTES:
        raise ValueError("Запись больше 64 МиБ")
    scans=[]; frame=None; seen={}; last_pose=None; last_stamp=None
    with path.open("rb") as stream:
        while True:
            line=stream.readline(MAX_LINE+1)
            if not line: break
            if len(line)>MAX_LINE-len(PREFIX):
                raise ValueError("Строка слишком длинная")
            obj,decoded=parse_record(PREFIX+line.rstrip(b"\r\n"))
            o=obj.get("odom")
            if not o or not fresh(o["stamp_ms"],obj["wall_ms"]): continue
            stamp=o["stamp_ms"]; pose=(o["x"],o["y"],o["yaw"])
            current=(o["frame"],o["child"])
            if frame is not None:
                if frame!=current or stamp<last_stamp:
                    raise ValueError("Смена одометрии")
                if stamp==last_stamp: continue
                if stamp-last_stamp>2000 or math.dist(pose[:2],last_pose[:2])>1.0 or abs(math.atan2(math.sin(pose[2]-last_pose[2]),math.cos(pose[2]-last_pose[2])))>.7:
                    raise ValueError("Разрыв или скачок одометрии")
            frame=current; last_stamp=stamp; last_pose=pose
            for name,scan in decoded.items():
                if scan is None or not fresh(scan.stamp,obj["wall_ms"]) or abs(scan.stamp-stamp)>50 or scan.stamp<=seen.get(name,0): continue
                seen[name]=scan.stamp
                sx,sy,sa=EXTRINSICS[name]
                origin=apply((sx,sy),pose[2],np.asarray(pose[:2]))
                points=[]
                for i,r in scan.valid():
                    if max(.05,scan.rmin)<=r<min(15.,scan.rmax):
                        a=pose[2]+sa+scan.amin+i*scan.increment
                        points.append((origin[0]+r*math.cos(a),origin[1]+r*math.sin(a)))
                if points:
                    scans.append(Scan(stamp/1000.,tuple(origin),tuple(map(tuple,_thin(points,MAX_POINTS)))))
                if len(scans)>MAX_SCANS:
                    raise ValueError("Слишком много сканов для офлайн ICP")
    if not scans: raise ValueError("Нет синхронных сканов")
    return tuple(scans)
