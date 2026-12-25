"""Tkinter read-only viewer for the existing authenticated SSHReader."""
from collections import deque
import json
from pathlib import Path
import queue
import threading
import time
import tkinter as tk
from tkinter import ttk, filedialog, messagebox

from lidar_protocol import (PREFIX, MAX_LINE, RESOLUTION, EXTRINSICS,
                            parse_record, fresh, points, raster_cells, relative_pose)


def run_reader(reader, stop, events):
    from ros_telemetry import _remote_python
    channel = None
    try:
        source = Path(__file__).with_name("lidar_bridge.py").read_text(encoding="utf-8")
        channel = reader.open_control_channel()
        channel.settimeout(4)
        channel.exec_command(_remote_python(reader.namespace, source))
        pending = b""
        stderr = ""
        ping = 0.0
        while not stop.is_set() and reader.is_ready():
            now = time.monotonic()
            if now >= ping:
                channel.sendall(b"ping\n")
                ping = now + 2
            if channel.recv_stderr_ready():
                stderr = (stderr + channel.recv_stderr(4096).decode("utf-8", "replace"))[-1000:]
            if channel.recv_ready():
                chunk = channel.recv(32768)
                if not chunk:
                    break
                pending += chunk
                while b"\n" in pending:
                    line, pending = pending.split(b"\n", 1)
                    if len(line) > MAX_LINE:
                        raise ValueError("Oversized lidar frame")
                    if line.startswith(PREFIX):
                        raw, decoded = parse_record(line)
                        offer(events, ("sample", (raw, decoded, time.monotonic())))
                if len(pending) > MAX_LINE:
                    raise ValueError("Oversized lidar frame")
            if channel.exit_status_ready() and not channel.recv_ready():
                raise RuntimeError(stderr.strip() or "LiDAR bridge exited")
            stop.wait(.02)
        if not stop.is_set():
            offer(events, ("error", "SSH connection closed"))
    except Exception as exc:
        if not stop.is_set():
            offer(events, ("error", str(exc)))
    finally:
        if channel is not None:
            channel.close()


def offer(events, event):
    try:
        events.put_nowait(event)
    except queue.Full:
        try:
            events.get_nowait()
        except queue.Empty:
            pass
        try:
            events.put_nowait(event)
        except queue.Full:
            pass


class LidarViewer:
    def __init__(self, parent, reader):
        self.reader = reader
        self.window = tk.Toplevel(parent)
        self.window.title("KUKA | LiDAR — диагностика")
        self.window.geometry("1040x760")
        self.window.minsize(720, 520)
        self.window.configure(bg="#15212b")
        self.window.protocol("WM_DELETE_WINDOW", self.close)
        self.window.transient(parent)
        self.window.bind("<Destroy>", self.on_destroy, add="+")
        self.stop = threading.Event()
        self.events = queue.Queue(maxsize=3)
        self.latest = None
        self.error = None
        self.record = None
        self.record_count = 0
        self.trail = deque(maxlen=1500)
        self.mode = tk.StringVar(value="Растр 5 см")
        self.zoom = tk.DoubleVar(value=8)
        self.front = tk.BooleanVar(value=True)
        self.rear = tk.BooleanVar(value=True)
        self.path = tk.BooleanVar(value=True)
        self.status = tk.StringVar(value="Подключение через общий SSH…")
        self.stats = tk.StringVar(value="Ожидание данных")
        self.record_status = tk.StringVar(value="")
        top = ttk.Frame(self.window, padding=10)
        top.pack(fill="x")
        ttk.Label(top, text="Лазерные сканы · система координат робота", font=("Segoe UI", 13, "bold")).pack(anchor="w")
        controls = ttk.Frame(top)
        controls.pack(fill="x", pady=(8, 2))
        ttk.Combobox(controls, textvariable=self.mode, values=("Растр 5 см", "Точки"), state="readonly", width=13).pack(side="left")
        for label, variable in (("Передний", self.front), ("Задний", self.rear), ("Одометрия", self.path)):
            ttk.Checkbutton(controls, text=label, variable=variable).pack(side="left", padx=8)
        ttk.Label(controls, text="Обзор, м").pack(side="left", padx=(8, 2))
        ttk.Scale(controls, from_=2, to=20, variable=self.zoom).pack(side="left", fill="x", expand=True)
        self.record_button = ttk.Button(controls, text="Запись JSONL…", command=self.toggle_record)
        self.record_button.pack(side="right", padx=8)
        ttk.Label(top, textvariable=self.status, wraplength=950).pack(anchor="w")
        ttk.Label(top, textvariable=self.stats, wraplength=950).pack(anchor="w")
        ttk.Label(top, textvariable=self.record_status).pack(anchor="w")
        self.canvas = tk.Canvas(self.window, background="#101a22", highlightthickness=0)
        self.canvas.pack(fill="both", expand=True, padx=10, pady=(0, 8))
        ttk.Label(self.window, text="Только диагностика · неизвестное пространство не считается свободным · контур корпуса условный · одометрия не локализация", wraplength=1000).pack(padx=10, pady=(0, 8))
        self.worker = threading.Thread(target=run_reader, args=(reader,self.stop,self.events), daemon=True)
        self.worker.start()
        self.timer = self.window.after(200, self.tick)

    def toggle_record(self):
        if self.record:
            self.finish_record()
            return
        path = filedialog.asksaveasfilename(parent=self.window, defaultextension=".jsonl", filetypes=[("LiDAR JSON Lines", "*.jsonl")])
        if not path:
            return
        try:
            self.record = open(path, "x", encoding="utf-8")
        except OSError as exc:
            messagebox.showerror("Запись", str(exc), parent=self.window)
            return
        self.record_count = 0
        self.record_button.config(text="Остановить запись")
        self.record_status.set("Запись полученных кадров (до 5 Гц)")

    def finish_record(self):
        if self.record:
            self.record.close()
            self.record = None
            self.record_button.config(text="Запись JSONL…")
            self.record_status.set(f"Сохранено кадров: {self.record_count}")

    def tick(self):
        while True:
            try:
                kind, payload = self.events.get_nowait()
            except queue.Empty:
                break
            if kind == "error":
                self.error = payload
                continue
            self.latest = payload
            raw, scans, recv = payload
            odom = raw.get("odom")
            if odom and fresh(odom["stamp_ms"], raw["wall_ms"]):
                if self.trail:
                    last = self.trail[-1]
                    if ((odom["frame"], odom["child"]) != (last["frame"], last["child"])
                        or odom["stamp_ms"] < last["stamp_ms"] or
                        (odom["x"]-last["x"])**2+(odom["y"]-last["y"])**2 > 4):
                        self.trail.clear()
                if not self.trail or odom["stamp_ms"] > self.trail[-1]["stamp_ms"]:
                    self.trail.append(odom)
            if self.record:
                try:
                    self.record.write(json.dumps(raw, separators=(",", ":"), allow_nan=False)+"\n")
                    self.record.flush()
                    self.record_count += 1
                    self.record_status.set(f"Запись: {self.record_count} кадров (до 5 Гц)")
                except (OSError, ValueError) as exc:
                    self.finish_record()
                    self.record_status.set("Ошибка записи: "+str(exc))
        self.draw()
        self.timer = self.window.after(200, self.tick)

    def draw(self):
        c = self.canvas
        c.delete("all")
        w, h = max(10,c.winfo_width()), max(10,c.winfo_height())
        cx, cy = w/2, h/2
        scale = min(w,h)/(2*max(2,self.zoom.get()))
        def xy(x,y): return cx-y*scale, cy-x*scale
        view = int(max(w,h)/scale/2)+1
        for i in range(-view,view+1):
            c.create_line(*xy(-view,i),*xy(view,i),fill="#22333e")
            c.create_line(*xy(i,-view),*xy(i,view),fill="#22333e")
        c.create_text(12,12,anchor="nw",fill="#a9c1ce",text="↑ перед робота  ·  сетка 1 м")
        raw = None
        if self.latest:
            raw, scans, received = self.latest
            transport_age = time.monotonic()-received
            if transport_age > .8 or self.error or not self.reader.is_ready():
                raw = None
                self.status.set("Поток остановлен / устарел · сканы скрыты")
            else:
                good = {k:s for k,s in scans.items() if s and fresh(s.stamp,raw["wall_ms"])}
                skew = abs(good["front"].stamp-good["rear"].stamp) if len(good)==2 else None
                self.status.set(f"Получение до 5 Гц · расхождение кадров: {skew if skew is not None else '—'} мс" +
                                (" · кадры не объединены" if skew is not None and skew>60 else ""))
                summary = []
                for name, enabled, color in (("front",self.front.get(),"#6ae3bd"),("rear",self.rear.get(),"#eeb266")):
                    s = good.get(name)
                    summary.append(("Передний" if name=="front" else "Задний") +
                                   (f": {sum(1 for _ in s.valid())}/{s.count} точек · ном. {1/s.scan_time:.1f} Гц" if s else ": нет свежего кадра"))
                    if not s or not enabled or (skew is not None and skew>60 and name=="rear" and self.front.get()):
                        continue
                    pts = points(s,name)
                    if self.mode.get()=="Растр 5 см":
                        for ix,iy in raster_cells(pts):
                            x1,y1=xy(ix*RESOLUTION,iy*RESOLUTION)
                            x2,y2=xy((ix+1)*RESOLUTION,(iy+1)*RESOLUTION)
                            if -5<=x1<=w+5 and -5<=y1<=h+5:
                                c.create_rectangle(min(x1,x2),min(y1,y2),max(x1,x2),max(y1,y2),fill=color,outline="")
                    else:
                        for x,y in pts:
                            a,b=xy(x,y)
                            if 0<=a<=w and 0<=b<=h: c.create_oval(a-1,b-1,a+1,b+1,fill=color,outline="")
                self.stats.set("  |  ".join(summary))
                odom=raw.get("odom")
                if self.path.get() and odom and fresh(odom["stamp_ms"],raw["wall_ms"]) and len(self.trail)>1:
                    coords=[]
                    for o in self.trail:
                        coords.extend(xy(*relative_pose(o["x"],o["y"],odom)))
                    c.create_line(*coords,fill="#85abed",width=2)
        if raw is None:
            self.stats.set("Нет свежих данных")
            if self.error: self.status.set("LiDAR: "+self.error)
            c.create_text(cx,cy-45,fill="#a9c1ce",text="Ожидание свежих кадров")
        # Schematic: only sensor positions are calibrated; no safety footprint.
        a,b=xy(.5,.3); d,e=xy(-.5,-.3)
        c.create_rectangle(min(a,d),min(b,e),max(a,d),max(b,e),fill="#263944",outline="#7895a2",dash=(4,3))
        c.create_line(*xy(0,0),*xy(.65,0),arrow="last",fill="#b7c9d2")
        for name,(x,y,_) in EXTRINSICS.items():
            a,b=xy(x,y)
            c.create_oval(a-4,b-4,a+4,b+4,fill="#6ae3bd" if name=="front" else "#eeb266",outline="")

    def on_destroy(self, event):
        if event.widget is self.window:
            self.stop.set()
            if self.record:
                self.record.close()
                self.record = None

    def close(self):
        self.stop.set()
        if self.record: self.finish_record()
        self.window.after_cancel(self.timer)
        self.window.destroy()


def open_lidar_viewer(parent, reader):
    if not reader or not reader.is_ready():
        messagebox.showinfo("LiDAR", "Сначала подключите ROS 2 / SSH.", parent=parent)
        return None
    return LidarViewer(parent, reader)

def open_station_lidar(app):
    """Thin hook for Control Station. Requires no active commissioning session."""
    existing = getattr(app, "_lidar_viewer", None)
    if existing is not None and existing.window.winfo_exists():
        existing.window.lift()
        return existing
    session = getattr(app, "real_session", None)
    other_windows = (getattr(app, name, None) for name in (
        "bench_dialog", "mapping_dialog", "mission_dialog", "work_mode_dialog",
        "guided_mapping_dialog", "rcm_state_dialog", "camera_preview_dialog",
        "readiness_dialog", "online_mapping_dialog", "live_exploration_dialog",
        "auto_mapping_dialog"))
    if (getattr(session, "busy", False) or getattr(app, "combined_armed", False)
            or any(d is not None and d.window.winfo_exists() for d in other_windows)):
        messagebox.showinfo("LiDAR", "Завершите ручное управление и закройте окна управления, картографии или камер.", parent=app.root)
        return None
    reader = app.connected_reader() if hasattr(app, "connected_reader") else getattr(app, "ros_reader", None)
    viewer = open_lidar_viewer(app.root, reader)
    if viewer:
        app._lidar_viewer = viewer
        viewer.window.grab_set()
    return viewer
