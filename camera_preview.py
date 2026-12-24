"""Rate-limited camera diagnostics; QR publication enabled only during preview."""
import base64
import json
import queue
import threading
import time
import tkinter as tk
from tkinter import ttk

from ros_telemetry import _remote_python

CAMERAS = {
    "Нижняя QR (mono)": "decoder/DownQRCameraImage",
    "Верхняя QR (mono)": "decoder/UpQRCameraImage",
    "Передняя 3D — ИК": "camera3d/front/ir_image",
    "Передняя 3D — глубина": "camera3d/front/depth_image",
    "Передняя 3D — RGB (если включена)": "camera3d/front/rgb_image",
}
MAX_DATA = 1024 * 1024
MAX_LINE = 1500000
PREFIX = b"KCAM1 "
REMOTE = r'''
import base64,json,select,sys,time
import rclpy
from rclpy.qos import QoSProfile,QoSReliabilityPolicy,QoSDurabilityPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import Int8
ns, suffix = sys.argv[1:3]
topic=ns+"/"+suffix
def emit(obj):
    print("KCAM1 "+json.dumps(obj,separators=(",",":")),flush=True)
rclpy.init()
node=rclpy.create_node("kuka_lab_camera_preview")
last=0.0
def cb(msg):
    global last
    now=time.monotonic()
    if now-last<0.5: return
    last=now
    n=len(msg.data)
    if n>1048576 or n!=msg.step*msg.height or not (0<msg.width<=4096 and 0<msg.height<=4096):
        emit({"type":"status","text":"Frame size unsupported (limit 1 MiB)"}); return
    emit({"type":"frame","width":msg.width,"height":msg.height,"step":msg.step,
          "encoding":msg.encoding,"big":int(msg.is_bigendian),
          "data":base64.b64encode(bytes(msg.data)).decode("ascii")})
qos=QoSProfile(depth=1,reliability=QoSReliabilityPolicy.BEST_EFFORT,
               durability=QoSDurabilityPolicy.VOLATILE)
sub=node.create_subscription(Image,topic,cb,qos)
emit({"type":"status","text":"Subscribed: "+topic})
heartbeat=time.monotonic()
next_status=0.0
mode={"decoder/DownQRCameraImage":1,"decoder/UpQRCameraImage":2}.get(suffix)
mode_topic=ns+"/decoder/img_publish_mode"
mode_pub=None
mode_sent=False
started=time.monotonic()
try:
    if mode is not None:
        mode_pub=node.create_publisher(Int8,mode_topic,10)
        emit({"type":"status","text":"Waiting for QR publication control"})
    while rclpy.ok() and time.monotonic()-heartbeat<8:
        if select.select([sys.stdin],[],[],0)[0]:
            line=sys.stdin.readline()
            if not line or line.strip()=="stop": break
            if line.strip()=="ping": heartbeat=time.monotonic()
        rclpy.spin_once(node,timeout_sec=0.1)
        now=time.monotonic()
        if mode_pub is not None and not mode_sent:
            # Wait for DDS discovery; never send mode to an unknown subscriber.
            if node.count_publishers(mode_topic)>1:
                raise RuntimeError("Another QR mode publisher exists; close other camera controls")
            if now-started>=0.5 and mode_pub.get_subscription_count()>0:
                mode_pub.publish(Int8(data=mode))
                mode_sent=True
                emit({"type":"status","text":"QR publication requested: "+str(mode)})
            elif now-started>=6:
                raise RuntimeError("QR publication control subscriber not discovered")
        if now>=next_status:
            if mode_pub is None or mode_sent:
                emit({"type":"status","text":"Publishers: "+str(node.count_publishers(topic))})
            next_status=now+3
finally:
    try:
        if mode_sent and rclpy.ok():
            if node.count_publishers(mode_topic)<=1:
                mode_pub.publish(Int8(data=0))
                # Give reliable DDS time to transmit before tearing down publisher.
                time.sleep(0.5)
            else:
                print("Another QR control publisher appeared; mode reset skipped",file=sys.stderr,flush=True)
    finally:
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
'''


def decode_frame(obj):
    """Return a PIL image, respecting ROS row padding and byte order."""
    import numpy as np
    from PIL import Image
    w,h,step=obj["width"],obj["height"],obj["step"]
    if any(type(x) is not int for x in (w,h,step)) or not (0<w<=4096 and 0<h<=4096 and 0<step and step*h<=MAX_DATA):
        raise ValueError("Invalid image dimensions")
    enc=obj["encoding"].lower()
    raw=base64.b64decode(obj["data"],validate=True)
    if len(raw)!=step*h:
        raise ValueError("Invalid image byte count")
    rows=np.frombuffer(raw,dtype=np.uint8).reshape(h,step)
    if enc in ("mono8","8uc1"):
        if step<w: raise ValueError("Invalid row stride")
        return Image.fromarray(rows[:,:w].copy())
    if enc in ("rgb8","bgr8","rgba8","bgra8"):
        c=4 if enc.endswith("a8") else 3
        if step<w*c: raise ValueError("Invalid row stride")
        rgb=rows[:,:w*c].reshape(h,w,c)[:,:,:3]
        if enc.startswith("bgr"): rgb=rgb[:,:,::-1]
        return Image.fromarray(rgb.copy())
    if enc in ("mono16","16uc1","16sc1","32fc1"):
        size=4 if enc=="32fc1" else 2
        if step<w*size: raise ValueError("Invalid row stride")
        kind={"32fc1":"f4","16sc1":"i2"}.get(enc,"u2")
        dtype=np.dtype((">" if obj["big"] else "<")+kind)
        values=rows[:,:w*size].copy().view(dtype).reshape(h,w).astype(np.float32)
        valid=np.isfinite(values)&(values>0)
        gray=np.zeros((h,w),np.uint8)
        if valid.any():
            lo,hi=np.percentile(values[valid],[2,98])
            if hi>lo: gray[valid]=np.clip((values[valid]-lo)*255/(hi-lo),0,255).astype(np.uint8)
            else: gray[valid]=128
        return Image.fromarray(gray)
    raise ValueError("Unsupported ROS encoding: "+enc)


class Stream:
    def __init__(self,reader,suffix):
        if suffix not in CAMERAS.values(): raise ValueError("Unknown camera")
        self.reader=reader
        self.suffix=suffix
        self.stop=threading.Event()
        self.latest=queue.Queue(maxsize=1)
        self.status="Connecting…"
        self.thread=threading.Thread(target=self.run,daemon=True)
    def start(self):
        self.thread.start()
    def close(self):
        self.stop.set()
    def run(self):
        ch=None
        tail=""
        try:
            ch=self.reader.open_control_channel()
            ch.settimeout(4)
            ch.exec_command(_remote_python(self.reader.namespace,REMOTE,(self.suffix,)))
            buf=b""
            next_ping=0
            while not self.stop.is_set() and self.reader.is_ready():
                now=time.monotonic()
                if now>=next_ping:
                    ch.sendall(b"ping\n"); next_ping=now+2
                if ch.recv_stderr_ready():
                    tail=(tail+ch.recv_stderr(4096).decode("utf-8","replace"))[-800:]
                if ch.recv_ready():
                    buf+=ch.recv(65536)
                    while b"\n" in buf:
                        line,buf=buf.split(b"\n",1)
                        if len(line)>MAX_LINE: raise ValueError("Oversized camera message")
                        if not line.startswith(PREFIX): continue
                        obj=json.loads(line[len(PREFIX):])
                        if obj.get("type")=="status": self.status=str(obj.get("text",""))[:300]
                        elif obj.get("type")=="frame":
                            try:
                                im=decode_frame(obj)
                                item=(time.monotonic(),im,obj["encoding"],im.size)
                                try: self.latest.get_nowait()
                                except queue.Empty: pass
                                self.latest.put_nowait(item)
                            except (ValueError,TypeError,KeyError) as exc: self.status=str(exc)
                    if len(buf)>MAX_LINE: raise ValueError("Oversized camera buffer")
                if ch.exit_status_ready() and not ch.recv_ready():
                    raise RuntimeError(tail.strip() or "Camera subscriber ended")
                self.stop.wait(.015)
            self.status="Stopped" if self.stop.is_set() else "SSH disconnected"
        except Exception as exc:
            self.status=str(exc)[:800]
        finally:
            if ch is not None:
                try:
                    ch.sendall(b"stop\n")
                    # Drain output so the remote finally block can complete.
                    deadline=time.monotonic()+3
                    while not ch.exit_status_ready() and time.monotonic()<deadline:
                        if ch.recv_ready(): ch.recv(65536)
                        if ch.recv_stderr_ready(): ch.recv_stderr(4096)
                        time.sleep(.025)
                except Exception: pass
                ch.close()


class CameraPreview:
    def __init__(self,app):
        self.app=app
        self.window=tk.Toplevel(app.root)
        self.window.title("KUKA | Камеры — только просмотр")
        self.window.geometry("860x690")
        self.window.protocol("WM_DELETE_WINDOW",self.close)
        self.stream=None
        self.last=None
        self.photo=None
        bar=ttk.Frame(self.window,padding=10)
        bar.pack(fill="x")
        self.choice=tk.StringVar(value=next(iter(CAMERAS)))
        self.select=ttk.Combobox(bar,textvariable=self.choice,values=list(CAMERAS),state="readonly",width=36)
        self.select.pack(side="left",padx=(0,8))
        self.start_button=ttk.Button(bar,text="Подключить",command=self.start)
        self.start_button.pack(side="left",padx=4)
        ttk.Button(bar,text="Остановить",command=self.stop).pack(side="left")
        self.message=tk.StringVar(value="Выберите источник. QR: публикация включается на время просмотра. До 2 кадров/с.")
        ttk.Label(self.window,textvariable=self.message,wraplength=810,padding=8).pack(fill="x")
        self.image=tk.Label(self.window,bg="#15212b",fg="#eeeeee",text="Нет изображения")
        self.image.pack(fill="both",expand=True,padx=10,pady=10)
        ttk.Label(self.window,text="Диагностика: один оператор QR-публикации; не используйте параллельно штатный просмотр. 16/32-bit: автоматическая шкала яркости. Кадр не является сигналом безопасности.",wraplength=810,padding=8).pack(fill="x")
        self.timer=self.window.after(100,self.tick)
    def start(self):
        if self.stream and self.stream.thread.is_alive(): return
        reader=self.app.connected_reader()
        if reader is None:
            self.message.set("Сначала подключите ROS 2 / SSH."); return
        if self.app.real_session.busy or getattr(self.app,"combined_armed",False):
            self.message.set("Сначала завершите испытание движения."); return
        self.last=None
        self.photo=None
        self.image.configure(image="",text="Ожидание кадра")
        self.stream=Stream(reader,CAMERAS[self.choice.get()])
        self.select.configure(state="disabled")
        self.start_button.configure(state="disabled")
        self.stream.start()
    def stop(self):
        if self.stream: self.stream.close()
        self.last=None
        self.photo=None
        self.image.configure(image="",text="Нет изображения")
    def tick(self):
        if self.stream:
            alive=self.stream.thread.is_alive()
            if not alive or self.stream.stop.is_set():
                self.last=None
                self.image.configure(image="",text="Нет изображения")
                self.message.set(self.stream.status)
                if not alive:
                    self.select.configure(state="readonly")
                    self.start_button.configure(state="normal")
            else:
                try:
                    self.last,im,enc,size=self.stream.latest.get_nowait()
                    from PIL import ImageTk
                    im.thumbnail((max(64,self.image.winfo_width()-8),max(64,self.image.winfo_height()-8)))
                    self.photo=ImageTk.PhotoImage(im,master=self.window)
                    self.image.configure(image=self.photo,text="")
                    self.detail=f"{size[0]}×{size[1]} · {enc}"
                except queue.Empty: pass
                age=None if self.last is None else time.monotonic()-self.last
                if age is None: self.message.set(self.stream.status+" · ожидание кадров")
                elif age>3:
                    self.image.configure(image="",text="Поток остановился / кадр устарел")
                    self.message.set(self.stream.status+f" · последнее изображение {age:.1f} с назад")
                else: self.message.set(f"{self.detail} · получен {age:.1f} с назад · {self.stream.status}")
        self.timer=self.window.after(100,self.tick)
    def close(self):
        if self.stream: self.stream.close()
        self.window.after_cancel(self.timer)
        self.window.destroy()
