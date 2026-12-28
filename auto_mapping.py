"""Deterministic synthetic exploration. No device I/O, poses in image cells only."""
from dataclasses import dataclass
import math
from exploration import plan_frontier

@dataclass(frozen=True)
class Raster:
    width: int
    height: int
    resolution: float
    pixels: bytes

def scenario():
    """Synthetic connected rooms; exterior is solid."""
    w, h = 96, 72
    cells = bytearray([0])*(w*h)
    for y in range(3,h-3):
        for x in range(3,w-3):
            cells[y*w+x]=255
    for y in range(3,h-3):
        if not 29 <= y <= 44:
            cells[y*w+47]=0
    for x0,y0,x1,y1 in ((18,11,25,24),(68,47,78,55),(67,10,78,15)):
        for y in range(y0,y1):
            for x in range(x0,x1):
                cells[y*w+x]=0
    return Raster(w,h,.2,bytes(cells)),(12,36)

def ray_cells(a,b):
    x,y=a; x1,y1=b
    dx=abs(x1-x); dy=-abs(y1-y)
    sx=1 if x<x1 else -1; sy=1 if y<y1 else -1
    err=dx+dy
    while True:
        yield x,y
        if (x,y)==b: return
        e=2*err
        # Both adjacent cells are checked on diagonal crossings (conservative).
        if e>=dy and e<=dx:
            yield x+sx,y
            yield x,y+sy
        if e>=dy: err+=dy; x+=sx
        if e<=dx: err+=dx; y+=sy

def observe(truth, observed, position):
    w,h=truth.width,truth.height
    x,y=position
    count=0
    for deg in range(360):
        a=math.radians(deg)
        goal=(x+round(22*math.cos(a)),y+round(22*math.sin(a)))
        for xx,yy in ray_cells(position,goal):
            if not (0<=xx<w and 0<=yy<h): break
            i=yy*w+xx
            value=truth.pixels[i]
            if observed[i]==128:
                observed[i]=value; count+=1
            if value==0: break
    return count

class Simulation:
    def __init__(self):
        self.truth,self.position=scenario()
        self.observed=bytearray([128])*len(self.truth.pixels)
        self.trace=[self.position]
        self.path=()
        self.frontier=None
        self.excluded=set()
        self.status="Готово"
        self.finished=False
        self.replans=0
        self.distance_m=0.
        self.scan()
    def raster(self):
        return Raster(self.truth.width,self.truth.height,self.truth.resolution,bytes(self.observed))
    @property
    def observed_percent(self):
        return 100*(len(self.observed)-self.observed.count(128))/len(self.observed)
    def scan(self):
        count=observe(self.truth,self.observed,self.position)
        if count: self.excluded.clear()
        return count
    def step(self):
        if self.finished: return
        if len(self.trace)>10000 or self.replans>=2000:
            self.finished=True; self.status="Достигнут предел симуляции"; return
        if not self.path:
            p=plan_frontier(self.raster(),self.position,excluded=self.excluded)
            self.replans+=1; self.frontier=p.frontier
            if not p.path:
                self.finished=True
                self.status="Нет доступных фронтиров (возможны неизведанные зоны)"
                return
            if len(p.path)==1:
                self.excluded.add(self.position)
                self.status="Повторный поиск фронтира"
                return
            self.path=p.path[1:]
        nxt=self.path[0]
        if abs(nxt[0]-self.position[0])+abs(nxt[1]-self.position[1])!=1:
            raise RuntimeError("Invalid synthetic step")
        self.position=nxt; self.path=self.path[1:]
        self.trace.append(nxt); self.distance_m+=self.truth.resolution
        self.scan()
        if not self.path: self.excluded.add(nxt)
        self.status="Исследование (симуляция)"

def diagnostic_lines(records, now):
    """Read-only display; no authority or permission to move."""
    out=["Реальный робот: автоматическое движение НЕ реализовано"]
    fields={
        "app_running_status":("current_map","task_desc","error_level","error_code"),
        "localizer_pose":("map_id","kuka_localizer_pose_quality","fps"),
        "planningStatus":("task_id","task_status","safe_status","error_code","remote_control_status"),
        "status":("mode","localizer_normal","emergency_on","touch_edge_on","raw_error_code"),
    }
    for topic, keys in fields.items():
        rec=records.get(topic)
        if not rec or not math.isfinite(now-rec[1]) or not 0<=now-rec[1]<=5:
            out.append(topic+": нет свежих данных"); continue
        data=rec[0]
        values=[]
        for key in keys:
            v=data.get(key,"—")
            if key=="error_code" and isinstance(v,list):
                v=[f"0x{i:04X}" for i in v if type(i) is int and i>0]
            values.append(f"{key}={v}")
        out.append(topic+": "+", ".join(values))
    return "\n".join(out)
