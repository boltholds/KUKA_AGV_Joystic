"""Bounded read-only LiDAR + odometry accumulation. No map installation or control."""
from collections import Counter
import json
import math
import queue
import threading
import time

from lidar_protocol import EXTRINSICS, fresh
from live_slam import IncrementalSLAM, raster
from PIL import Image, ImageDraw
from survey_geometry import geometry as body_geometry

RES=.10
MAX_CELLS=60000
MAX_FRAMES=6000
MAX_RADIUS=50.
SYNC_MS=50.
MAX_GAP_MS=2000.
MAX_KEYFRAMES=600
MAX_KEYFRAME_BYTES=48*1024*1024

def transform(x,y,pose):
    c,s=math.cos(pose[2]),math.sin(pose[2])
    return pose[0]+c*x-s*y,pose[1]+s*x+c*y

class Survey:
    def __init__(self):
        self.slam=IncrementalSLAM()
        self.origin=None
        self.frame=None
        self.last_stamp=None
        self.last_pose=None
        self.seen={}
        self.votes=Counter()
        self.last_bin={}
        self.frames=0
        self.trail=[]
        self.reason="Ожидание синхронных кадров"
        self.frozen=False
        self.keyframes=[]
        self.keyframe_bytes=0
        self.keyframe_pose=None
        self.keyframe_stamp=None
        self.keyframes_truncated=False

    def freeze(self,reason):
        self.frozen=True
        self.reason=reason
        return False

    def add(self,raw,scans,received,now):
        if self.frozen: return False
        odom=raw.get("odom")
        if not odom or not 0<=now-received<=.8 or not fresh(odom["stamp_ms"],raw["wall_ms"]):
            self.reason="Нет свежей одометрии"; return False
        stamp=odom["stamp_ms"]
        pose=(odom["x"],odom["y"],odom["yaw"])
        frame=(odom["frame"],odom["child"])
        if not all(math.isfinite(v) for v in (*pose,stamp)):
            return self.freeze("Некорректная одометрия")
        if self.last_stamp is not None:
            ds=stamp-self.last_stamp
            if ds<0 or frame!=self.frame:
                return self.freeze("Смена одометрии: начните новую запись")
            if ds>MAX_GAP_MS:
                return self.freeze("Разрыв данных: карта остановлена")
            if ds==0: return False
            da=abs(math.atan2(math.sin(pose[2]-self.last_pose[2]),math.cos(pose[2]-self.last_pose[2])))
            if math.dist(pose[:2],self.last_pose[:2])>1.0 or da>.7:
                return self.freeze("Скачок одометрии: карта остановлена")
        valid={name:s for name,s in scans.items() if name in EXTRINSICS and s is not None
               and fresh(s.stamp,raw["wall_ms"]) and abs(s.stamp-stamp)<=SYNC_MS
               and s.stamp>self.seen.get(name,0)}
        if not valid:
            self.reason="Ожидание сканов с близкими метками времени"; return False
        if self.origin is None:
            self.origin=pose
            self.frame=frame
        ox,oy,oa=self.origin
        dx,dy=pose[0]-ox,pose[1]-oy
        c,s=math.cos(oa),math.sin(oa)
        local=(c*dx+s*dy,-s*dx+c*dy,pose[2]-oa)
        if math.hypot(*local[:2])>MAX_RADIUS or self.frames>=MAX_FRAMES:
            return self.freeze("Достигнут лимит записи")
        cells=set()
        for name,scan in valid.items():
            sx,sy,sa=EXTRINSICS[name]
            for i,r in scan.valid():
                if not max(.05,scan.rmin)<=r<min(15.,scan.rmax): continue
                a=scan.amin+i*scan.increment+sa
                x,y=transform(sx+r*math.cos(a),sy+r*math.sin(a),local)
                if math.hypot(x,y)<=MAX_RADIUS:
                    cells.add((math.floor(x/RES),math.floor(y/RES)))
        if len(set(self.votes)|cells)>MAX_CELLS:
            return self.freeze("Достигнут лимит ячеек")
        b=int(stamp//1000)
        for p in cells:
            if self.last_bin.get(p)!=b:
                self.votes[p]+=1
                self.last_bin[p]=b
        for name,scan in valid.items(): self.seen[name]=scan.stamp
        self.frames+=1
        self.capture_keyframe(raw,valid,local,stamp)
        self.last_stamp=stamp; self.last_pose=pose
        if not self.trail or math.dist(local[:2],self.trail[-1][:2])>=.05 or abs(local[2]-self.trail[-1][2])>=.05:
            self.trail.append(local)
        self.slam.update(valid,local,stamp)
        if self.slam.full: return self.freeze(self.slam.reason)
        self.reason=self.slam.reason
        return True

    def capture_keyframe(self,raw,valid,pose,stamp):
        if self.keyframes_truncated or not isinstance(raw.get("scans"),dict): return
        prev=self.keyframe_pose
        if prev is not None and math.dist(prev[:2],pose[:2])<.06 and abs(math.atan2(math.sin(pose[2]-prev[2]),math.cos(pose[2]-prev[2])))<.05 and stamp-self.keyframe_stamp<1000: return
        record=dict(schema=1,wall_ms=raw["wall_ms"],odom=raw["odom"],scans={name:raw["scans"].get(name) if name in valid else None for name in EXTRINSICS})
        line=json.dumps(record,separators=(",",":"),allow_nan=False)+"\n"
        n=len(line.encode("utf-8"))
        if len(self.keyframes)>=MAX_KEYFRAMES or self.keyframe_bytes+n>MAX_KEYFRAME_BYTES:
            self.keyframes_truncated=True; return
        self.keyframes.append(line); self.keyframe_bytes+=n
        self.keyframe_pose=pose; self.keyframe_stamp=stamp

    def snapshot(self):
        return dict(frames=self.frames, keyframes=len(self.keyframes), keyframes_truncated=self.keyframes_truncated, cells=tuple((x,y,n) for (x,y),n in self.votes.items()),
                    trail=tuple(self.trail), reason=self.reason, frozen=self.frozen,
                    frame=self.frame, resolution=RES, occupancy=self.slam.cells,
                    slam_trail=tuple(self.slam.trail), slam_accepted=self.slam.accepted,
                    slam_rejected=self.slam.rejected, slam_rms=self.slam.rms,
                    occupancy_resolution=.05, loop_closure=self.slam.loop_applied,
                    loop_constraints=self.slam.graph.loops, graph_nodes=len(self.slam.graph.poses),
                    loop_attempts=self.slam.graph.attempts, loop_truncated=self.slam.graph.truncated,
                    loop_result=self.slam.loop_result)

class LiveSurvey:
    def __init__(self,reader):
        from lidar_viewer import run_reader
        self.stop_event=threading.Event()
        self.events=queue.Queue(maxsize=3)
        self.model=Survey()
        self.reader=reader
        self.lock=threading.Lock()
        self.latest=self.model.snapshot()
        self.reader_thread=threading.Thread(target=run_reader,args=(reader,self.stop_event,self.events),daemon=True)
        self.worker=threading.Thread(target=self.run,daemon=True)
        self.reader_thread.start(); self.worker.start()

    def run(self):
        last_sample=time.monotonic()
        try:
            while not self.stop_event.is_set():
                try: kind,data=self.events.get(timeout=.25)
                except queue.Empty:
                    if not self.reader.is_ready():
                        self.model.freeze("SSH отключён"); break
                    if self.model.last_stamp is not None and time.monotonic()-last_sample>2:
                        self.model.freeze("Поток остановлен"); break
                    continue
                if kind=="error":
                    self.model.freeze(str(data)); break
                if self.model.add(*data,time.monotonic()): last_sample=time.monotonic()
                elif self.model.last_stamp is not None and time.monotonic()-last_sample>2:
                    self.model.freeze("Нет синхронных кадров")
                with self.lock: self.latest=self.model.snapshot()
                if self.model.frozen: break
        except Exception as exc:
            self.model.freeze("Ошибка данных: "+str(exc))
        finally:
            self.stop_event.set()
            normal=not self.model.frozen
            if normal:
                self.model.freeze("Запись остановлена")
                if self.model.slam.graph.loops and not self.model.slam.graph.truncated:
                    self.model.reason="Оптимизация графа поз…"
                    with self.lock: self.latest=self.model.snapshot()
                try:
                    self.model.slam.finalize()
                except Exception as exc:
                    self.model.slam.loop_result="Оптимизация не выполнена: "+str(exc)
                self.model.reason=self.model.slam.loop_result
            with self.lock: self.latest=self.model.snapshot()

    def save_keyframes(self,path):
        if not self.stop_event.is_set() or self.worker.is_alive():
            raise RuntimeError("Остановите запись")
        if not self.model.keyframes: raise ValueError("Нет ключевых кадров")
        with open(path,"x",encoding="utf-8",newline="") as file:
            file.writelines(self.model.keyframes)

    def stop(self):
        self.stop_event.set()

    def snapshot(self):
        with self.lock: return self.latest

def save_snapshot(path,snapshot):
    # Deliberately disjoint from importable occupancy map schema.
    with open(path,"x",encoding="utf-8") as f:
        json.dump({"schema":"kuka-diagnostic-survey-v1","navigation_usable":False,
                   **snapshot},f,ensure_ascii=False,allow_nan=False)

def render(snapshot,width,height):
    w=min(1000,max(10,int(width))); h=min(750,max(10,int(height)))
    if snapshot.get("occupancy"):
        image,origin=raster(snapshot["occupancy"])
        ih,iw=image.shape
        scale=min((w-8)/iw,(h-8)/ih)
        rw,rh=max(1,int(iw*scale)),max(1,int(ih*scale))
        pic=Image.fromarray(image).convert("RGB").resize((rw,rh),Image.Resampling.NEAREST)
        canvas=Image.new("RGB",(w,h),(17,30,41)); left,top=(w-rw)//2,(h-rh)//2
        canvas.paste(pic,(left,top))
        draw=ImageDraw.Draw(canvas)
        def xy(p):
            return (left+(p[0]-origin[0])/.05*rw/iw,top+rh-(p[1]-origin[1])/.05*rh/ih)
        path=[xy(p) for p in snapshot.get("slam_trail",())]
        if len(path)>1: draw.line(path,fill=(60,140,235),width=2)
        if path:
            body=body_geometry(image,origin,.05,snapshot["slam_trail"][-1])
            def edge(p): return left+p[0]*rw/iw,top+p[1]*rh/ih
            vertices=[edge(p) for p in body.corners]
            draw.line(vertices+[vertices[0]],fill=(243,181,104),width=2)
            draw.line([edge(body.centre),edge(body.heading)],fill=(243,181,104),width=2)
            for name,p in body.sensors:
                x,y=edge(p); draw.ellipse((x-2,y-2,x+2,y+2),fill=(70,220,205) if name=="front" else (243,181,104))
            x,y=path[-1]; draw.ellipse((x-2,y-2,x+2,y+2),fill=(243,181,104))
        return f"P6\n{w} {h}\n255\n".encode()+canvas.tobytes()
    cells=snapshot["cells"]; trail=snapshot["trail"]
    coords=[(x*RES,y*RES) for x,y,n in cells]+[(p[0],p[1]) for p in trail]+[(0.,0.)]
    xmin=min(p[0] for p in coords)-.4; xmax=max(p[0] for p in coords)+.4
    ymin=min(p[1] for p in coords)-.4; ymax=max(p[1] for p in coords)+.4
    # Positive x right, positive y up, initial odometry frame; same scale both axes.
    scale=min((w-8)/max(1.,xmax-xmin),(h-8)/max(1.,ymax-ymin))
    def pix(x,y):
        return int(w/2+(x-(xmin+xmax)/2)*scale),int(h/2-(y-(ymin+ymax)/2)*scale)
    buf=bytearray(b"\x11\x1e\x29"*(w*h))
    def dot(x,y,color,r=0):
        a,b=pix(x,y)
        for iy in range(max(0,b-r),min(h,b+r+1)):
            for ix in range(max(0,a-r),min(w,a+r+1)):
                k=(iy*w+ix)*3; buf[k:k+3]=color
    radius=max(0,min(2,int(scale*RES/2)))
    stride=max(1,(len(cells)+14999)//15000)
    for x,y,n in cells[::stride]: dot((x+.5)*RES,(y+.5)*RES,b"\x65\xd6\xb1" if n>=3 else b"\x76\x87\x99",radius)
    for x,y,_ in trail: dot(x,y,b"\x82\xa6\xf3",1)
    if trail: dot(*trail[-1][:2],b"\xf3\xb5\x68",3)
    return f"P6\n{w} {h}\n255\n".encode()+buf
