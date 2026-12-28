"""Pose-relative diagnostic geometry; never changes the occupancy raster."""
from dataclasses import dataclass
import math
import numpy as np
from lidar_protocol import EXTRINSICS
from map_view import AGV_LENGTH_M, AGV_WIDTH_M


@dataclass(frozen=True)
class Body:
    corners: tuple
    sensors: tuple
    unknown: tuple
    occupied: int
    centre: tuple
    heading: tuple


def geometry(pixels,origin,res,pose):
    """Image pixel-edge coordinates, x right/y down. Assumes pose at body centre."""
    if pose is None: return None
    if not all(math.isfinite(v) for v in (*origin,res,*pose)) or res<=0: raise ValueError('Invalid geometry')
    h,w=pixels.shape; x,y,yaw=pose; c,s=math.cos(yaw),math.sin(yaw)
    def world(u,v): return x+c*u-s*v,y+s*u+c*v
    def px(u,v):
        a,b=world(u,v); return (a-origin[0])/res,h-(b-origin[1])/res
    a,b=AGV_LENGTH_M/2,AGV_WIDTH_M/2
    corners=tuple(px(u,v) for u,v in ((a,b),(a,-b),(-a,-b),(-a,b)))
    sensors=tuple((name,px(sx,sy)) for name,(sx,sy,_) in EXTRINSICS.items())
    # Only cells whose centres lie in the assumed physical footprint; no clearing.
    x0=max(0,math.floor(min(p[0] for p in corners))); x1=min(w,math.ceil(max(p[0] for p in corners)))
    y0=max(0,math.floor(min(p[1] for p in corners))); y1=min(h,math.ceil(max(p[1] for p in corners)))
    unknown=[]; occupied=0
    for row in range(y0,y1):
        for col in range(x0,x1):
            dx=origin[0]+(col+.5)*res-x; dy=origin[1]+(h-row-.5)*res-y
            if abs(c*dx+s*dy)>a or abs(-s*dx+c*dy)>b: continue
            if pixels[row,col]==128: unknown.append((col,row))
            elif pixels[row,col]==0: occupied+=1
    return Body(corners,sensors,tuple(unknown),occupied,px(0,0),px(a,0))
