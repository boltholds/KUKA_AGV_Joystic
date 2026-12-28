"""Snapshot-local rectangle annotations. They never alter or redact sensor data."""
from dataclasses import dataclass
import numpy as np
from guided_mapping import validate_raster

MAX_ZONES=16


@dataclass(frozen=True)
class Zone:
    kind: str
    x0: int
    y0: int
    x1: int
    y1: int


def rectangle(kind,a,b):
    if kind not in ('priority','forbidden'): raise ValueError('Неизвестный тип зоны')
    if len(a)!=2 or len(b)!=2 or any(type(v) is not int for v in (*a,*b)):
        raise ValueError('Некорректные координаты зоны')
    return Zone(kind,min(a[0],b[0]),min(a[1],b[1]),max(a[0],b[0]),max(a[1],b[1]))


def masks(model,zones):
    validate_raster(model)
    if len(zones)>MAX_ZONES: raise ValueError('Лимит: 16 зон на снимок')
    h,w=model.height,model.width
    priority=np.zeros((h,w),bool); forbidden=np.zeros((h,w),bool)
    for z in zones:
        if (z.kind not in ('priority','forbidden') or
            any(type(v) is not int for v in (z.x0,z.y0,z.x1,z.y1)) or
            not (0<=z.x0<=z.x1<w and 0<=z.y0<=z.y1<h)):
            raise ValueError('Зона вне снимка')
        target=priority if z.kind=='priority' else forbidden
        target[z.y0:z.y1+1,z.x0:z.x1+1]=True
    priority &= ~forbidden
    return priority,forbidden


def checked_mask(mask,shape):
    if mask is None: return np.zeros(shape,bool)
    if not isinstance(mask,np.ndarray) or mask.dtype!=np.bool_ or mask.shape!=shape:
        raise ValueError('Некорректная маска зон')
    return mask


def frontier_metrics(clusters,unknown,priority):
    """Count distinct immediate unknown neighbours, not predicted sensor visibility."""
    h,w=unknown.shape
    result=[]
    for group in clusters:
        cells=set()
        preferred=False
        for x,y in group:
            preferred |= bool(priority[y,x])
            for u,v in ((x-1,y),(x+1,y),(x,y-1),(x,y+1)):
                if 0<=u<w and 0<=v<h and unknown[v,u]:
                    cells.add((u,v))
                    preferred |= bool(priority[v,u])
        result.append((preferred,len(cells)))
    return tuple(result)
