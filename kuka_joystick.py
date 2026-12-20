"""KUKA joystick prototype. MQTT is subscription-only; motion is simulated."""
import json
import math
import queue
import time
import tkinter as tk
from tkinter import ttk, simpledialog, messagebox
from motor_controller import MotorController, SimulationWorker
from kuka_driver.joystick import JoystickSimulation
from bench_desktop import BenchDialog, pad_key
from main_bench import MainBenchSession, COMBINED_KEYS, axis_mode, combined_completed
from robot_shadow import MotionShadow
from focus_guard import safe_focus_get, physical_hold, physical_hold_state, continuous_supported
from ros_telemetry import SSHReader, TOPICS as ROS_TOPICS, summary as ros_summary
from connection_settings import ConnectionSettings, load_connection_settings
from datetime import datetime, timezone

NS = "uagv/v2/kuka/"
TOPICS = ("connection", "state", "visualization", "factsheet")

# KUKA reports state every 30 s; use a generous display-only stale threshold.
STALE_AFTER = {"state": 75, "visualization": 5}

def decode_telemetry(topic, payload, serial):
    """Accept only telemetry from the selected robot. Never interpret as commands."""
    prefix = NS + serial + "/"
    if not topic.startswith(prefix) or len(payload) > 2_000_000:
        return None
    kind = topic[len(prefix):]
    if kind not in TOPICS:
        return None
    try:
        data = json.loads(payload)
    except (ValueError, UnicodeError, RecursionError):
        return None
    if not isinstance(data, dict):
        return None
    if "serialNumber" in data and str(data["serialNumber"]) != serial:
        return None
    return kind, data

def field(data, name):
    return data.get(name) if isinstance(data, dict) else None

def display(value, unit=""):
    if value is None:
        return "—"
    if isinstance(value, bool):
        return "yes" if value else "no"
    if isinstance(value, (int, float)):
        if isinstance(value, float) and not math.isfinite(value):
            return "—"
        return f"{value:.3f}".rstrip("0").rstrip(".") + unit if isinstance(value, float) else str(value) + unit
    if isinstance(value, str):
        return value.replace("\n", " ")[:200] + unit
    return "—"

def freshness(kind, data, retained, received, now, wall_now):
    age = max(0, now - received)
    if retained:
        return f"RETAINED · received {age:.0f}s ago; not live"
    limit = STALE_AFTER.get(kind)
    if limit is None:
        return f"last report received {age:.0f}s ago"
    try:
        stamp = data.get("timestamp")
        if not isinstance(stamp, str):
            raise ValueError("missing timestamp")
        stamp = datetime.fromisoformat(stamp.replace("Z", "+00:00"))
        if stamp.tzinfo is None:
            raise ValueError("missing timezone")
        source_age = (wall_now - stamp).total_seconds()
    except (ValueError, TypeError, OverflowError):
        return f"received {age:.0f}s ago · timestamp unverified" + (" · STALE" if age > limit else "")
    if age > limit or source_age > limit:
        return f"STALE · received {age:.0f}s ago"
    if source_age < -10:
        return f"received {age:.0f}s ago · source clock ahead"
    return f"received {age:.0f}s ago"

def telemetry_summary(messages, now, wall_now):
    lines = []
    for kind in TOPICS:
        if kind not in messages:
            lines.append(f"{kind}: waiting for data")
            continue
        data, retained, received = messages[kind]
        lines.append(f"{kind}: {freshness(kind, data, retained, received, now, wall_now)}")
        lines.append(f"  source time: {display(data.get('timestamp'))}")
        if kind == "connection":
            lines.append(f"  reported connection: {display(data.get('connectionState'))}")
            lines.append(f"  protocol: {display(data.get('version'))}")
        if kind in ("state", "visualization"):
            pos, vel = data.get("agvPosition"), data.get("velocity")
            lines.append(f"  position: x={display(field(pos, 'x'))}  y={display(field(pos, 'y'))} m")
            lines.append(f"  heading: {display(field(pos, 'theta'), ' rad')} | map: {display(field(pos, 'mapId'))}")
            lines.append(f"  localized: {display(field(pos, 'positionInitialized'))}")
            lines.append(f"  velocity: vx={display(field(vel, 'vx'))}  vy={display(field(vel, 'vy'))} m/s")
            lines.append(f"  angular: {display(field(vel, 'omega'), ' rad/s')}")
        if kind == "state":
            battery, safety = data.get("batteryState"), data.get("safetyState")
            lines.append(f"  mode: {display(data.get('operatingMode'))} | driving: {display(data.get('driving'))}")
            lines.append(f"  paused: {display(data.get('paused'))}")
            lines.append(f"  battery: {display(field(battery, 'batteryCharge'), '%')} | charging: {display(field(battery, 'charging'))}")
            lines.append(f"  voltage: {display(field(battery, 'batteryVoltage'), ' V')}")
            lines.append(f"  reported E-stop: {display(field(safety, 'eStop'))}")
            lines.append(f"  reported field violation: {display(field(safety, 'fieldViolation'))}")
            lines.append(f"  order: {display(data.get('orderId'))} | node: {display(data.get('lastNodeId'))}")
            errors = data.get("errors")
            lines.append(f"  errors: {len(errors) if isinstance(errors, list) else '—'}")
            if isinstance(errors, list):
                for error in errors[:20]:
                    lines.append(f"    {display(field(error, 'errorLevel'))}: {display(field(error, 'errorType'))} {display(field(error, 'errorDescription'))}")
        lines.append("")
    return "\n".join(lines).rstrip()

def set_changed(variable,value):
    if variable.get()!=value: variable.set(value)

def axes(x, y):
    length = max(1.0, math.hypot(x, y))
    return x / length, y / length

def step(pose, v, w, dt):
    x, y, a = pose
    mid = a + w * dt / 2
    return (x + v * math.cos(mid) * dt, y + v * math.sin(mid) * dt,
            (a + w * dt + math.pi) % (2 * math.pi) - math.pi)

class App:
    def __init__(self, root):
        self.root = root
        root.title("KUKA Lab | Joystick simulator")
        root.geometry("1200x900")
        root.minsize(850, 680)
        root.configure(bg="#101820")
        self.bg, self.panel, self.fg, self.accent = "#101820", "#1a2734", "#e7eef6", "#65d6b1"
        style = ttk.Style(root)
        style.theme_use("clam")
        style.configure("TButton", padding=8)
        style.configure("TEntry", padding=5)
        self.client = None
        self.events = queue.Queue(maxsize=256)
        self.generation = 0
        self.messages = {}
        self.ros_messages = {}
        self.shadow = MotionShadow()
        self.view_mode = tk.StringVar(value="Simulation")
        self.shadow_status = tk.StringVar(value="Robot feedback not connected")
        self.ros_events = queue.Queue(maxsize=256)
        self.ros_generation = 0
        self.ros_reader = None
        self.bench_dialog = None
        self.real_session = MainBenchSession()
        self.combined_armed=False
        self.control_mode = tk.StringVar(value="Simulation")
        self.real_verified = tk.BooleanVar(value=False)
        self.real_status = tk.StringVar(value="Simulation — no hardware commands")
        self.real_mouse = False
        self.real_pressed = set()
        self._pad_key=None
        self._map_key=None
        self.last_visual=-1.
        config_error = None
        try:
            settings = load_connection_settings()
        except RuntimeError as exc:
            settings = ConnectionSettings()
            config_error = str(exc)
        self.ros_status = tk.StringVar(value=config_error or "ROS 2 disconnected")
        self.ssh_host = tk.StringVar(value=settings.robot_host)
        self.ssh_user = tk.StringVar(value=settings.ssh_user)
        self.ros_ns = tk.StringVar(value=settings.ros_namespace)
        self.keys = set()
        self.drag = False
        self.xy = (0., 0.)
        self.motor = MotorController(max_v=2.0)
        self.motor_worker = SimulationWorker(self.motor)
        self.motor_worker.start()
        self.driver_sim = JoystickSimulation(self.motor.max_v, self.motor.max_w)
        self.pose = self.driver_sim.pose
        self.path = [(0., 0.)]
        self.last = time.monotonic()
        self.max_v = tk.DoubleVar(value=.2)
        self.max_w = tk.DoubleVar(value=.5)
        self.status = tk.StringVar(value="Disconnected")
        self.host = tk.StringVar(value=settings.mqtt_host)
        self.serial = tk.StringVar(value=settings.robot_id)
        del settings
        self.user = tk.StringVar()
        self.password = tk.StringVar()
        top = tk.Frame(root,bg=self.bg)
        top.pack(fill="x",padx=20,pady=(15,5))
        self.label(top,"KUKA LAB",self.bg,19).pack(side="left")
        self.label(top,"SIMULATION / EXPLICIT REAL BENCH  •  FEEDBACK SHADOW",self.bg,11,self.accent).pack(side="right")
        cfg = tk.Frame(root,bg=self.panel)
        cfg.pack(fill="x",padx=20,pady=8,ipady=8)
        for i,(name,var,width) in enumerate((("Broker",self.host,17),("Serial",self.serial,13),("User (optional)",self.user,13),("Password",self.password,13))):
            self.label(cfg,name,self.panel,10).grid(row=0,column=i,padx=8,sticky="w")
            ttk.Entry(cfg,textvariable=var,width=width,show="*" if i==3 else "").grid(row=1,column=i,padx=8,sticky="ew")
        ttk.Button(cfg,text="Connect / subscribe",command=self.connect).grid(row=1,column=4,padx=8)
        ttk.Button(cfg,text="Disconnect",command=self.disconnect).grid(row=1,column=5,padx=8)
        ssh = tk.Frame(root,bg=self.panel)
        ssh.pack(fill="x",padx=20,pady=(0,8),ipady=6)
        for i,(name,var,width) in enumerate((("Robot SSH host",self.ssh_host,17),("SSH user",self.ssh_user,12),("ROS namespace",self.ros_ns,32))):
            self.label(ssh,name,self.panel,10).grid(row=0,column=i,padx=8,sticky="w")
            ttk.Entry(ssh,textvariable=var,width=width).grid(row=1,column=i,padx=8,sticky="ew")
        ttk.Button(ssh,text="Connect ROS 2",command=self.connect_ros).grid(row=1,column=3,padx=8)
        ttk.Button(ssh,text="Disconnect ROS 2",command=self.disconnect_ros).grid(row=1,column=4,padx=8)
        tk.Label(ssh,textvariable=self.ros_status,bg=self.panel,fg=self.accent,anchor="w",width=95,height=2,wraplength=950,justify="left").grid(row=2,column=0,columnspan=5,padx=8,sticky="w")
        ttk.Button(ssh,text="Bench pulse…",command=self.open_bench).grid(row=3,column=0,columnspan=2,padx=8,pady=4,sticky="w")
        body = tk.Frame(root,bg=self.bg); body.pack(fill="both",expand=True,padx=20,pady=8)
        left = tk.Frame(body,bg=self.panel,width=350); left.pack(side="left",fill="y",expand=False,padx=(0,8)); left.pack_propagate(False)
        right = tk.Frame(body,bg=self.panel); right.pack(side="right",fill="both",expand=True,padx=(8,0))
        self.label(left,"Virtual joystick",self.panel,15).pack(pady=(12,3))
        self.control_select=ttk.Combobox(left,textvariable=self.control_mode,values=("Simulation","Real all","Real bench","Real tray","Real lift"),state="readonly",width=18)
        self.control_select.pack(pady=3)
        self.control_select.bind("<<ComboboxSelected>>",self.control_changed)
        self.input_hint=self.label(left,"SIM: SPACE + WASD / drag; ↑↓ lift",self.panel,10)
        self.input_hint.pack()
        self.real_panel=tk.Frame(left,bg=self.panel)
        self.real_check=ttk.Checkbutton(self.real_panel,variable=self.real_verified,text="Restrained stand / guards / E-stop verified",command=self.real_check_changed)
        self.real_check.pack()
        self.real_prepare=ttk.Button(self.real_panel,text="Prepare real robot",command=self.prepare_real)
        self.real_prepare.pack(pady=2)
        tk.Label(self.real_panel,textvariable=self.real_status,bg=self.panel,fg="#f3b568",width=39,height=3,wraplength=295,justify="center").pack(pady=2)
        self.pad = tk.Canvas(left,width=270,height=250,bg=self.panel,highlightthickness=0,takefocus=True)
        self.pad.pack(pady=5)
        self.pad.bind("<ButtonPress-1>",self.press)
        self.pad.bind("<B1-Motion>",self.move)
        root.bind("<ButtonRelease-1>",self.release)
        self.pad.bind("<Leave>",lambda e:self.release(e))
        self.value = self.label(left,"",self.panel,11,self.accent); self.value.configure(width=33,height=2,wraplength=310); self.value.pack()
        self.motor_state = self.label(left,"",self.panel,10); self.motor_state.pack()
        ttk.Button(left,text="Clear input (not hardware stop)",command=self.clear_input).pack(pady=(5,0))
        self.sim_scales=[]
        self.sim_settings=tk.Frame(left,bg=self.panel); self.sim_settings.pack(fill="x")
        for name,var,minv,maxv in (("Sim linear (m/s)",self.max_v,.05,2.0),("Sim angular (rad/s)",self.max_w,.1,.8)):
            self.label(self.sim_settings,name,self.panel,10).pack()
            scale_widget=tk.Scale(self.sim_settings,from_=minv,to=maxv,resolution=.05,orient="horizontal",variable=var,bg=self.panel,fg=self.fg,highlightthickness=0,length=200)
            scale_widget.pack(); self.sim_scales.append(scale_widget)
        ttk.Button(self.sim_settings,text="Reset simulation / center",command=self.reset).pack(pady=6)
        view_bar=tk.Frame(right,bg=self.panel); view_bar.pack(fill="x",padx=10,pady=(10,4))
        ttk.Combobox(view_bar,textvariable=self.view_mode,values=("Simulation","Robot shadow","Reported map pose"),state="readonly",width=21).pack(side="left")
        ttk.Button(view_bar,text="Reset shadow",command=self.shadow.reset).pack(side="right")
        ttk.Button(view_bar,text="Motion settings…",command=self.motion_settings).pack(side="right",padx=8)
        tk.Label(right,textvariable=self.shadow_status,bg=self.panel,fg=self.accent,anchor="w",justify="left",width=45,height=2,wraplength=0).pack(fill="x",padx=10)
        self.map = tk.Canvas(right,width=410,height=225,bg="#111e29",highlightthickness=0)
        self.map.pack(fill="both",expand=True,padx=10,pady=5)
        self.label(right,"Robot telemetry (MQTT / ROS 2)",self.panel,13).pack(anchor="w",padx=10)
        tk.Label(right,textvariable=self.status,bg=self.panel,fg=self.accent,anchor="w").pack(fill="x",padx=10)
        self.label(right,"Reported data only — not a safety indicator",self.panel,10).pack(anchor="w",padx=10)
        notebook=ttk.Notebook(right)
        notebook.pack(fill="both",expand=True,padx=10,pady=(5,12))
        summary,raw=ttk.Frame(notebook),ttk.Frame(notebook)
        ros,ros_raw=ttk.Frame(notebook),ttk.Frame(notebook)
        motor_tab=ttk.Frame(notebook)
        notebook.add(motor_tab,text="Motor lab")
        motor_bar=ttk.Frame(motor_tab); motor_bar.pack(fill="x",padx=4,pady=4)
        ttk.Button(motor_bar,text="Copy control log",command=self.copy_control_log).pack(side="right")
        self.motor_text=self.text_view(motor_tab)
        notebook.add(ros,text="ROS 2 state")
        notebook.add(ros_raw,text="ROS 2 JSON")
        notebook.add(summary,text="VDA state")
        notebook.add(raw,text="VDA JSON")
        self.ros_text=self.text_view(ros)
        ros_bar=ttk.Frame(ros_raw); ros_bar.pack(fill="x",padx=4,pady=4)
        self.ros_topic=tk.StringVar(value="status")
        ttk.Combobox(ros_bar,textvariable=self.ros_topic,values=list(ROS_TOPICS),state="readonly",width=24).pack(side="left")
        ttk.Button(ros_bar,text="Copy JSON",command=self.copy_ros_json).pack(side="right")
        self.ros_raw=self.text_view(ros_raw)
        self.telemetry=self.text_view(summary)
        toolbar=ttk.Frame(raw); toolbar.pack(fill="x",padx=4,pady=4)
        self.raw_topic=tk.StringVar(value="state")
        ttk.Combobox(toolbar,textvariable=self.raw_topic,values=TOPICS,state="readonly",width=15).pack(side="left")
        ttk.Button(toolbar,text="Copy JSON",command=self.copy_json).pack(side="right")
        self.raw_text=self.text_view(raw)
        self.rendered={}
        self.last_render=-1.0
        root.bind("<KeyPress>",self.keydown)
        root.bind("<KeyRelease>",self.keyup)
        root.bind("<FocusOut>",lambda e:root.after_idle(self.check_focus))
        root.bind("<Unmap>",lambda e:self.clear_input() if e.widget is root else None)
        root.protocol("WM_DELETE_WINDOW",self.close)
        self.tick()

    def label(self,parent,text,bg,size,fg=None):
        return tk.Label(parent,text=text,bg=bg,fg=fg or self.fg,font=("Segoe UI",size))

    def text_view(self,parent):
        frame=ttk.Frame(parent); frame.pack(fill="both",expand=True)
        widget=tk.Text(frame,bg="#111e29",fg=self.fg,font=("Consolas",10),wrap="word",height=12,relief="flat",state="disabled")
        scroll=ttk.Scrollbar(frame,command=widget.yview)
        widget.configure(yscrollcommand=scroll.set)
        scroll.pack(side="right",fill="y"); widget.pack(side="left",fill="both",expand=True)
        return widget

    def replace_text(self,widget,value):
        if self.rendered.get(widget)==value:
            return
        position=widget.yview()[0]
        widget.configure(state="normal"); widget.delete("1.0","end")
        widget.insert("1.0",value); widget.configure(state="disabled")
        widget.yview_moveto(position)
        self.rendered[widget]=value

    def copy_control_log(self):
        self.root.clipboard_clear()
        self.root.clipboard_append(self.real_session.status+"\n"+"\n".join(self.real_session.log))

    def copy_json(self):
        record=self.messages.get(self.raw_topic.get())
        if record:
            self.root.clipboard_clear()
            self.root.clipboard_append(json.dumps(record[0],ensure_ascii=False,indent=2))

    def copy_ros_json(self):
        record=self.ros_messages.get(self.ros_topic.get())
        if record:
            self.root.clipboard_clear()
            self.root.clipboard_append(json.dumps(record[0],ensure_ascii=False,indent=2))

    def open_bench(self):
        if self.real_session.busy:
            self.real_status.set("Finish main-pad session before opening separate bench")
            return
        if self.bench_dialog and self.bench_dialog.window.winfo_exists():
            self.bench_dialog.window.lift()
            return
        reader=self.connected_reader()
        if reader is None:
            self.ros_status.set("Connect ROS 2 first (one SSH login for telemetry and control)")
            return
        self.clear_input()
        self.bench_dialog=BenchDialog(self.root,reader)

    def connected_reader(self):
        reader=self.ros_reader
        target=(self.ssh_host.get().strip(),self.ssh_user.get().strip(),self.ros_ns.get().strip())
        return reader if reader is not None and (reader.host,reader.user,reader.namespace)==target and reader.is_ready() else None

    def connect_ros(self):
        if self.real_session.busy or (self.bench_dialog and self.bench_dialog.window.winfo_exists() and self.bench_dialog.busy):
            self.ros_status.set("Finish the active bench session before reconnecting")
            return
        if self.connected_reader() is not None:
            self.ros_status.set("ROS 2 already connected — reuse authenticated SSH")
            return
        host,user,ns=self.ssh_host.get().strip(),self.ssh_user.get().strip(),self.ros_ns.get().strip()
        if not host or not user or not ns:
            self.ros_status.set("Enter SSH host, user and ROS namespace")
            return
        try:
            password=load_connection_settings().password_for(host,user,ns)
        except RuntimeError as exc:
            self.ros_status.set(str(exc))
            return
        if password is None:
            password=simpledialog.askstring("Robot SSH", "SSH password (blank for existing key / agent):",show="*",parent=self.root)
            if password is None:
                return
        self.start_ros_reader(host,user,ns,password)

    def start_ros_reader(self,host,user,ns,password):
        self.disconnect_ros()
        self.shadow.reset()
        self.view_mode.set("Robot shadow")
        g=self.ros_generation
        def offer(kind,payload):
            try: self.ros_events.put_nowait((g,kind,payload))
            except queue.Full: pass
        self.ros_reader=SSHReader(host,user,password,ns,offer)
        self.ros_status.set("Connecting SSH…")
        self.ros_reader.start()

    def disconnect_ros(self):
        if self.real_session.busy or getattr(self,"combined_armed",False):
            self.clear_input()
        if self.bench_dialog and self.bench_dialog.window.winfo_exists() and self.bench_dialog.busy:
            self.bench_dialog.end_hold(); self.bench_dialog.cancel.set()
        self.ros_generation+=1
        if self.ros_reader:
            self.ros_reader.close()
            self.ros_reader=None
        self.ros_messages.clear()
        self.shadow.disconnect()
        self.ros_status.set("ROS 2 disconnected")

    def motion_settings(self):
        # No setting changes can be sent while a physical control channel exists.
        if self.real_session.busy or (self.bench_dialog and self.bench_dialog.window.winfo_exists()):
            messagebox.showinfo("Motion settings", "End the remote session and close Bench pulse first.", parent=self.root)
            return
        self.clear_input()
        self.real_verified.set(False)
        self.real_status.set("Not prepared — no hardware commands")
        window = tk.Toplevel(self.root)
        window.title("Motion settings")
        window.transient(self.root)
        window.resizable(False, False)
        window.grab_set()
        body = ttk.Frame(window, padding=16)
        body.pack(fill="both", expand=True)
        ttk.Label(body, text="Local simulation", font=("TkDefaultFont", 11, "bold")).pack(anchor="w")
        values = []
        def slider(label, initial, low, high, step):
            var = tk.DoubleVar(window, value=initial)
            ttk.Label(body, text=label).pack(anchor="w")
            tk.Scale(body, from_=low, to=high, resolution=step, orient="horizontal",
                     length=300, variable=var).pack(fill="x")
            values.append(var)
        slider("Linear velocity (m/s)", self.max_v.get(), .05, 2., .05)
        slider("Angular velocity (rad/s)", self.max_w.get(), .1, .8, .05)
        slider("Linear acceleration (m/s²)", self.motor.acceleration, .05, 1.5, .05)
        slider("Angular acceleration (rad/s²)", self.motor.angular_acceleration, .1, 2., .05)
        ttk.Separator(body).pack(fill="x", pady=8)
        ttk.Label(body, text="Real chassis — restrained bench", font=("TkDefaultFont", 11, "bold")).pack(anchor="w")
        v, w = self.real_session.speeds
        slider("Linear request (m/s)", v, .01, .03, .005)
        slider("Angular request (rad/s)", w, .01, .03, .005)
        ttk.Label(body, text="Real acceleration fixed: 0.5 m/s² (drive), 0.4 rad/s² (turn).\n"
                  "Existing zero requests, tray and lift profiles unchanged.\n"
                  "Requires fresh preparation; higher speeds are simulation only.",
                  justify="left", wraplength=350).pack(anchor="w", pady=4)
        def apply():
            if self.real_session.busy:
                messagebox.showerror("Motion settings", "Remote session is active.", parent=window)
                return
            sv, sw, sa, swa, rv, rw = (var.get() for var in values)
            self.real_session.configure_speeds(rv, rw)
            self.motor.configure_ramp(sa, swa)
            self.max_v.set(sv)
            self.max_w.set(sw)
            window.destroy()
        buttons = ttk.Frame(body)
        buttons.pack(fill="x", pady=(8,0))
        ttk.Button(buttons, text="Apply", command=apply).pack(side="right")
        ttk.Button(buttons, text="Cancel", command=window.destroy).pack(side="right", padx=8)

    def real_mode(self):
        return self.control_mode.get() in ("Real all","Real bench","Real tray","Real lift")

    def tray_mode(self):
        return self.control_mode.get() in ("Real all","Real tray","Real lift")

    def combined_mode(self):
        return self.control_mode.get()=="Real all"

    def lift_mode(self):
        return self.control_mode.get()=="Real lift"

    def control_changed(self,event=None):
        self.clear_input()
        self.real_verified.set(False)
        if self.real_mode():
            self.real_panel.pack(before=self.pad,pady=4)
            self.sim_settings.pack_forget()
            self.input_hint.config(text="ALL: WASD / Q/E / ↑↓ — keyboard" if self.combined_mode() else "LIFT: ↑/↓ one full cycle; release cannot stop" if self.lift_mode() else "TRAY: Q/E — one short jog" if self.tray_mode() else "REAL: hold WASD or drag pad; release to stop")
            self.real_check.configure(text="Unloaded stand / clear area / E-stop" if self.combined_mode() else "Unloaded lift / clear area / local E-stop verified" if self.lift_mode() else "Free tray / stand / E-stop verified" if self.tray_mode() else "Restrained stand / guards / E-stop verified")
            self.real_status.set("Not prepared — no hardware commands")
            self.view_mode.set("Robot shadow")
        else:
            self.real_panel.pack_forget()
            self.sim_settings.pack(fill="x")
            self.input_hint.config(text="SIM: SPACE + WASD / drag; ↑↓ lift")
        for widget in self.sim_scales:
            widget.configure(state="disabled" if self.real_mode() else "normal")

    def real_check_changed(self):
        if not self.real_verified.get() and (self.real_session.busy or getattr(self,"combined_armed",False)):
            self.clear_input()

    def prepare_real(self):
        if not self.real_mode() or not self.real_verified.get() or self.real_session.busy:
            return
        if not continuous_supported():
            self.real_status.set("Continuous Real bench requires Windows physical input polling")
            return
        if self.bench_dialog and self.bench_dialog.window.winfo_exists():
            self.real_status.set("Close the separate Bench pulse window first")
            return
        reader=self.connected_reader()
        if reader is None:
            self.real_status.set("Connect ROS 2 first — no second SSH login")
            return
        if hasattr(self,"combined_armed") and self.combined_mode():
            if not messagebox.askokcancel("Real all — supervised bench",
                    "WASD: held chassis. Q/E: bounded tray hold test. Arrows: one full lift cycle. "
                    "Lift cannot be cancelled by release, app close or SSH loss.\n\n"
                    "Confirm approved unloaded stand, free wheels and tray, clear pinch points, "
                    "local operator and hardware E-stop. Do not use another controller.",
                    parent=self.root):
                return
            if any(physical_hold_state(k,False) is not False for k in COMBINED_KEYS):
                self.real_status.set("Release all motion keys before preparing")
                return
            self.clear_input()
            self.real_pressed.clear()
            self.combined_armed=True
            self.pad.focus_set()
            self.view_mode.set("Robot shadow")
            self.real_status.set("SELECT axis with a key; press again after READY")
            return
        if self.tray_mode() and self.lift_mode():
            if not messagebox.askokcancel("Real lift — full cycle",
                    "One arrow requests a complete OEM lift cycle. Releasing the key, "
                    "closing the app or losing SSH WILL NOT cancel the task.\n\n"
                    "Confirm the unloaded approved bench, clear pinch points and local operator "
                    "with independently available hardware E-stop. Do not use any other controller.",
                    parent=self.root):
                return
        self.clear_input()
        self.view_mode.set("Robot shadow")
        started=self.real_session.start(reader,mode="lift_cycle" if self.lift_mode() else "tray_pulse") if self.tray_mode() else self.real_session.start(reader)
        if started:
            self.control_select.configure(state="disabled")
            self.real_prepare.configure(state="disabled")
            self.real_status.set(self.real_session.status)

    def check_focus(self):
        focus=safe_focus_get(self.root)
        session=getattr(self,"real_session",None)
        if session is not None and focus is not self.pad and session.pending_key():
            session.clear_pending()
        if session is not None and session.busy and session.ready_until and focus is not self.pad:
            if not session.go.is_set() and not self.drag:
                # Preparation is not motion. Allow the operator to click the pad
                # explicitly if Windows did not grant programmatic focus.
                return
            self.clear_input()
            session.stop("Main pad focus lost — no automatic restart")
            return
        if (focus is None or focus.winfo_toplevel() is not self.root
                or isinstance(focus,(tk.Entry,ttk.Entry,ttk.Combobox,tk.Text))):
            if self.keys or self.drag:
                self.clear_input()

    def clear_input(self):
        self.combined_armed=False
        self.keys.clear(); self.drag=False; self.xy=(0.,0.)
        self.real_mouse=False
        self.real_session.clear_pending()
        if self.real_session.busy:
            self.real_session.stop()
        self.motor.stop("input released")
        self.driver_sim.stop()
    def release_real_input(self):
        self.drag=False; self.real_mouse=False; self.xy=(0.,0.)
        self.real_session.release()

    def reset(self):
        self.clear_input(); self.driver_sim.reset(); self.pose=self.driver_sim.pose; self.path=[(0.,0.)]
    def press(self,e):
        if self.tray_mode():
            return
        if self.real_mode() and not (self.real_session.ready() and self.real_verified.get()):
            return
        if self.real_mode():
            self.real_session.clear_pending()
        self.pad.focus_set(); self.drag=True; self.real_mouse=self.real_mode(); self.move(e)
        if self.real_mouse and self.real_session.ready():
            # On Windows the focus change may settle after this mouse callback.
            # Retry input evaluation only, never a command, while still held.
            self.root.after_idle(lambda: self.move(e) if self.drag and self.real_mouse and self.real_session.ready() else None)
    def move(self,e):
        if not self.drag: return
        if self.real_mode():
            key=pad_key(e.x-35,e.y-25,radius=95,deadzone=25)
            if self.real_session.active_key and key!=self.real_session.active_key:
                self.release_real_input()
            elif key and self.real_session.ready() and safe_focus_get(self.root) is self.pad:
                self.real_session.begin(key,self.real_verified.get() and physical_hold(key,True))
            return
        self.xy=axes((e.x-135)/95,(125-e.y)/95)
    def release(self,e=None):
        if self.drag:
            if self.real_mode():
                self.release_real_input()
            else:
                self.clear_input()
    def combined_keydown(self,key,fresh,widget):
        """One channel at a time; first key selects axis, fresh press starts it."""
        mode=axis_mode(key)
        if mode is None or not fresh or widget is not self.pad:
            return
        if not self.combined_armed or not self.real_verified.get() or safe_focus_get(self.root) is not self.pad:
            return
        session=self.real_session
        if session.busy and session.go.is_set():
            if session.mode!='lift_cycle' and session.active_key and key!=session.active_key:
                self.release_real_input()
            return  # no queued cross-axis intent
        if not physical_hold(key,False) or any(physical_hold_state(k,False) is not False for k in COMBINED_KEYS if k!=key):
            return
        if session.busy:
            if session.mode==mode and session.ready():
                session.begin(key,True)
            return
        if self.bench_dialog and self.bench_dialog.window.winfo_exists():
            self.clear_input()
            self.real_status.set("Close the separate Bench pulse window first")
            return
        reader=self.connected_reader()
        if reader is None:
            self.clear_input()
            self.real_status.set("Connect ROS 2 first")
            return
        if session.start(reader,mode=mode):
            self.control_select.configure(state="disabled")
            self.real_prepare.configure(state="disabled")
            self.real_status.set("Preflight: release key, then press again after READY")

    def keydown(self,e):
        if self.real_mode():
            key=e.keysym.lower()
            if key=="escape":
                self.clear_input(); return "break"
            fresh=key not in self.real_pressed
            self.real_pressed.add(key)
            if hasattr(self,"combined_armed") and self.combined_mode():
                self.combined_keydown(key.upper(),fresh,e.widget)
                return "break"
            if self.tray_mode():
                if self.lift_mode():
                    if key in ("up","down") and fresh and e.widget is self.pad and self.real_session.ready():
                        other=("DOWN" if key=="up" else "UP")
                        allowed=(self.real_verified.get() and safe_focus_get(self.root) is self.pad
                                 and physical_hold(key.upper(),False)
                                 and physical_hold_state(other,False) is False
                                 and all(physical_hold_state(k,False) is False for k in "WASDQE"))
                        self.real_session.begin(key.upper(),allowed)
                    return "break"
                if key in ("q","e") and fresh and e.widget is self.pad and self.real_session.ready():
                    allowed=(self.real_verified.get() and safe_focus_get(self.root) is self.pad
                             and physical_hold(key.upper(),False)
                             and all(physical_hold_state(k,False) is False for k in "WASDQE" if k!=key.upper()))
                    self.real_session.begin(key.upper(),allowed)
                elif key in ("up","down"):
                    set_changed(self.real_status,"Lift locked — feedback / stop unverified; use Simulation for arrows")
                return "break"
            if key in ("w","a","s","d") and e.widget is self.pad:
                if fresh:
                    allowed=(self.real_verified.get() and not self.drag
                             and safe_focus_get(self.root) is self.pad
                             and physical_hold(key.upper(),False))
                    if self.real_session.ready() and allowed and not self.real_session.pending_key():
                        # Require a single direction for a new direct command.
                        if all(physical_hold_state(k,False) is False for k in "WASD" if k!=key.upper()):
                            self.real_session.begin(key.upper(),True)
                        elif self.real_session.rearming:
                            self.real_session.request_switch(key.upper(),allowed)
                    elif self.real_session.request_switch(key.upper(),allowed):
                        self.real_mouse=False
                return "break"
            return
        if isinstance(e.widget,(tk.Entry,ttk.Entry,ttk.Combobox,tk.Text)): return
        if e.keysym=="Escape": self.clear_input(); return
        self.keys.add(e.keysym.lower())
    def keyup(self,e):
        self.real_pressed.discard(e.keysym.lower())
        if self.real_mode():
            if e.keysym.upper()==self.real_session.pending_key():
                self.real_session.clear_pending()
            if not self.real_mouse and e.keysym.upper()==self.real_session.active_key:
                self.release_real_input()
            return
        self.keys.discard(e.keysym.lower())
        if e.keysym.lower()=="space" and not self.drag:
            self.motor.submit(0,0,False)
    def input_axes(self):
        if self.drag: return self.xy
        if "space" not in self.keys: return 0.,0.
        return axes(float("d" in self.keys)-float("a" in self.keys),
                    float("w" in self.keys)-float("s" in self.keys))
    def offer(self,g,kind,payload):
        try: self.events.put_nowait((g,kind,payload))
        except queue.Full: pass
    def connect(self):
        self.disconnect()
        try:
            import paho.mqtt.client as mqtt
            host=self.host.get().strip()
            serial=self.serial.get().strip()
            if not host or not serial.isascii() or not serial.isdecimal(): raise ValueError("Check host and serial")
            g=self.generation
            client=mqtt.Client(mqtt.CallbackAPIVersion.VERSION2,protocol=mqtt.MQTTv311)
            if self.user.get(): client.username_pw_set(self.user.get(),self.password.get())
            prefix=NS+serial+"/"
            def on_connect(c,u,flags,reason,properties):
                if reason.is_failure:
                    self.offer(g,"status",f"Connection rejected: {reason}"); return
                self.offer(g,"session","Broker connected — subscribing")
                result,_=c.subscribe([(prefix+t,0) for t in TOPICS])
                if result != mqtt.MQTT_ERR_SUCCESS:
                    self.offer(g,"status",f"Subscription request failed: {result}")
            def on_subscribe(c,u,mid,reasons,properties):
                denied=[str(reason) for reason in reasons if reason.is_failure]
                self.offer(g,"status","Subscription rejected: "+", ".join(denied) if denied else "MQTT subscribed — read only")
            def on_disconnect(c,u,flags,reason,properties):
                self.offer(g,"session",f"Disconnected: {reason}")
            def on_message(c,u,m):
                decoded=decode_telemetry(m.topic,m.payload,serial)
                if decoded is not None:
                    kind,data=decoded
                    self.offer(g,"message",(kind,data,m.retain,time.monotonic()))
            client.on_connect=on_connect
            client.on_disconnect=on_disconnect
            client.on_subscribe=on_subscribe
            client.on_message=on_message
            client.on_connect_fail=lambda c,u:self.offer(g,"status","Broker unavailable — retrying")
            self.client=client
            self.status.set("Connecting…")
            client.connect_async(host,1883,keepalive=20)
            client.loop_start()
        except Exception as exc:
            self.status.set(str(exc))
    def disconnect(self):
        self.generation+=1
        if self.client:
            self.client.disconnect()
            self.client.loop_stop()
            self.client=None
        self.messages.clear()
        self.status.set("Disconnected")
    def close(self):
        if self.real_session.busy:
            self.clear_input()
            messagebox.showwarning("Real bench","Wait for the remote session to end. Use hardware E-stop if needed.",parent=self.root)
            return
        if self.bench_dialog and self.bench_dialog.window.winfo_exists():
            self.bench_dialog.close()
            if self.bench_dialog.window.winfo_exists():
                return
        self.motor_worker.close()
        self.disconnect_ros()
        self.disconnect()
        self.root.destroy()
    def motor_summary(self,history,now):
        frame=history[-1]
        lines=[
            "LOCAL SIMULATION — model output only; real bench is separate",
            f"Driver core: {self.driver_sim.driver.last_reason}",
            f"State: {frame.state}",
            f"Requested v={frame.target_v:+.3f} m/s  w={frame.target_w:+.3f} rad/s",
            f"Output    v={frame.v:+.3f} m/s  w={frame.w:+.3f} rad/s",
            f"Selected simulation limits: {self.max_v.get():.2f} m/s, {self.max_w.get():.2f} rad/s",
            f"Real chassis profile: {self.real_session.speeds[0]:.3f} m/s, {self.real_session.speeds[1]:.3f} rad/s (bench only)",
            f"Ramp: {self.motor.acceleration:.2f} m/s², {self.motor.angular_acceleration:.2f} rad/s²",
            f"Input watchdog: {self.motor.timeout*1000:.0f} ms (simulation only)",
            f"Local lift model: {self.driver_sim.lift_fraction*100:.0f}% (synthetic travel; ↑/↓)",
            "",
            "REAL KUKA — ROS 2 reported actuator telemetry, read only",
        ]
        record=self.ros_messages.get("status")
        if record:
            data,received=record
            age=max(0,now-received)
            lines.append(f"Sample age: {age:.1f}s" + (" — STALE" if age>5 else ""))
            for key in ("left_cmd_speed","right_cmd_speed","left_speed","right_speed",
                        "left_current","right_current","fused_v","fused_w","motor_enabled","pod_angle","pod_height","lift_speed","lift_cmd_speed","lift_current","pod_current","motion_state","uplimit_on","downlimit_on","rotatelimit_on"):
                lines.append(f"  {key}: {display(data.get(key))}")
        else:
            lines.append("Waiting for ROS 2 status")
        if self.real_session.log:
            lines[0:0]=["MAIN REAL BENCH LOG",self.real_session.status,*list(self.real_session.log)[-20:],""]
        lines.extend(["","LOCAL COMMAND LOG (latest 12 frames)",
                      "   seq       target v/w          output v/w       state"])
        for item in history[-12:]:
            lines.append(f"{item.sequence:6d}  {item.target_v:+.2f}/{item.target_w:+.2f}   "
                         f"{item.v:+.2f}/{item.w:+.2f}   {item.state}")
        return "\n".join(lines)

    def draw_motion_view(self,now):
        c=self.map
        W,H=max(c.winfo_width(),10),max(c.winfo_height(),10)
        mode=self.view_mode.get()
        v,w=self.shadow.velocities(now)
        data=self.shadow.latest if self.shadow.fresh(now) else None
        if data is not None:
            set_changed(self.shadow_status,"ROS feedback: v "+display(v," m/s")+"  ω "+display(w," rad/s")+"\nWheel L "+display(data.get("left_speed"))+"  R "+display(data.get("right_speed"))+" (raw)")
        else:
            set_changed(self.shadow_status,"ROS feedback unavailable or stale — shadow frozen")
        if mode=="Reported map pose":
            pose=self.shadow.mapped_pose(now)
            if pose is None:
                key=(mode,W,H,None)
                if key==self._map_key: return
                self._map_key=key; c.delete("all")
                c.create_text(W/2,H/2,text="Reported map pose unavailable\nLocalization invalid or telemetry stale",fill=self.fg,justify="center")
                return
            X,Y,A=pose; scale=70; grid=.5; segments=[]; title="REPORTED MAP POSE"; color="#65d6b1"
        elif mode=="Robot shadow":
            X,Y,A=self.shadow.pose; scale=500; grid=.1; segments=self.shadow.segments(); title="VELOCITY SHADOW — relative estimate, not chassis pose"; color="#65d6b1"
            if v is None or w is None:
                title+=" (frozen / unavailable)"
        else:
            X,Y,A=self.pose; scale=70; grid=1.; segments=[self.path]; title="SIMULATION — not robot pose"; color="#f3b568"
        key=(mode,W,H,X,Y,A,title,tuple((len(seg),seg[0],seg[-1]) for seg in segments if seg))
        if key==self._map_key: return
        self._map_key=key; c.delete("all")
        def p(a,b): return W/2+(a-X)*scale,H/2-(b-Y)*scale
        for i in range(math.floor((X-W/(2*scale))/grid)-1,math.ceil((X+W/(2*scale))/grid)+1):
            xx,_=p(i*grid,Y); c.create_line(xx,0,xx,H,fill="#293b4b")
        for i in range(math.floor((Y-H/(2*scale))/grid)-1,math.ceil((Y+H/(2*scale))/grid)+1):
            _,yy=p(X,i*grid); c.create_line(0,yy,W,yy,fill="#293b4b")
        for segment in segments:
            if len(segment)>1: c.create_line(*[coord for xy in segment for coord in p(*xy)],fill="#65d6b1",width=2)
        cx,cy=p(X,Y); pts=[]
        # Fixed display size so centimetre-scale bench motion is visible.
        for a,b in ((22,0),(-15,12),(-15,-12)):
            pts.extend((cx+a*math.cos(A)-b*math.sin(A),cy-a*math.sin(A)-b*math.cos(A)))
        c.create_polygon(*pts,fill=color,outline="")
        c.create_text(8,8,text=title,anchor="nw",fill=self.fg,width=max(100,W-16))
        c.create_text(8,H-8,text=f"x={X:.3f} m  y={Y:.3f} m  θ={A:.3f} rad  ·  grid {grid:g} m",anchor="sw",fill=self.fg)

    def tick(self):
        now=time.monotonic(); dt=min(now-self.last,.1); self.last=now
        for _ in range(100):
            try: g,k,v=self.events.get_nowait()
            except queue.Empty: break
            if g!=self.generation: continue
            if k=="session":
                self.messages.clear()
                self.status.set(v)
            elif k=="status": self.status.set(v)
            elif k=="message": self.messages[v[0]]=v[1:]
        for _ in range(100):
            try: g,k,v=self.ros_events.get_nowait()
            except queue.Empty: break
            if g!=self.ros_generation: continue
            if k=="ended":
                self.ros_messages.clear()
                self.shadow.disconnect()
                self.ros_status.set("ROS 2 disconnected: "+v)
                self.ros_reader=None
                if self.real_session.busy or self.combined_armed: self.clear_input()
            elif k=="status": self.ros_status.set(v)
            elif k=="sample":
                kind,data,received,sample_time,sequence=v
                self.ros_messages[kind]=(data,received)
                if kind=="status":
                    self.shadow.observe(data,received,sample_time,sequence)
                set_changed(self.ros_status,"ROS 2 connected — shared SSH; see sample age")
        ready,done=self.real_session.poll()
        if ready and self.real_mode():
            if safe_focus_get(self.root) is not self.pad:
                self.real_session.clear_pending()
            self.pad.focus_set()
        if done:
            self.drag=False; self.real_mouse=False
            # Reopen an idle, freshly checked channel. A pending switch can
            # proceed only if the new key is still physically and freshly held.
            reader=self.connected_reader()
            rearming=(self.real_session.rearmable and self.real_mode() and not self.tray_mode()
                      and self.real_verified.get() and safe_focus_get(self.root) is self.pad
                      and reader is not None and self.real_session.start(reader,rearm=True))
            if not rearming:
                self.real_session.clear_pending()
                keep_combined=(self.combined_mode() and self.combined_armed
                               and self.real_verified.get() and reader is not None
                               and safe_focus_get(self.root) is self.pad
                               and combined_completed(self.real_session))
                if not keep_combined:
                    self.combined_armed=False
                    self.real_verified.set(False)
                self.control_select.configure(state="readonly")
                self.real_prepare.configure(state="normal")
        self.check_focus()
        if self.real_session.busy:
            allowed=(self.real_mode() and self.real_verified.get()
                     and safe_focus_get(self.root) is self.pad)
            if self.real_session.active_key:
                if self.combined_mode():
                    allowed=allowed and all(physical_hold_state(k,False) is False for k in COMBINED_KEYS
                                            if k!=self.real_session.active_key)
                physical=physical_hold_state(self.real_session.active_key,self.real_mouse)
                if allowed and physical is False:
                    # Windows may report the release before Tk dispatches KeyRelease.
                    self.release_real_input()
                else:
                    self.real_session.refresh(allowed and physical is True)
            pending=self.real_session.pending_key()
            if pending:
                physical=physical_hold_state(pending,False)
                single=all(physical_hold_state(k,False) is False for k in "WASD" if k!=pending)
                self.real_session.service_switch(allowed and self.connected_reader() is not None,
                                                 physical is True,single)
            set_changed(self.real_status,self.real_session.status)
        elif done:
            status=self.real_session.status
            if self.combined_mode() and self.combined_armed:
                status+="; verify rest, then SELECT next axis"
            set_changed(self.real_status,status)
        if self.real_mode():
            x,y={"W":(0.,1.),"S":(0.,-1.),"A":(-1.,0.),"D":(1.,0.)}.get(self.real_session.active_key,(0.,0.))
            self.motor.submit(0.,0.,False)
        else:
            x,y=self.input_axes()
            deadman=self.drag or "space" in self.keys
            self.motor.submit(y*self.max_v.get(),-x*self.max_w.get(),deadman)
            self.driver_sim.advance_lift("up" in self.keys, "down" in self.keys, dt)
        history=self.motor.snapshot()
        command=history[-1]
        v,w=command.v,command.w
        self.pose=self.driver_sim.advance(command,dt)
        self.motor_state.config(text=("REAL ALL · one active axis" if self.combined_mode() else "REAL LIFT · one full cycle" if self.lift_mode() else "REAL TRAY · one jog" if self.tray_mode() else "REAL BENCH · hold to move") if self.real_mode() else f"SIM: {command.state} · lift {self.driver_sim.lift_fraction*100:.0f}%")
        if math.hypot(self.pose[0]-self.path[-1][0],self.pose[1]-self.path[-1][1])>.015:
            self.path.append(self.pose[:2]); self.path=self.path[-1500:]
        pad_key_now=(round(x,3),round(y,3),self.real_mode())
        if pad_key_now!=self._pad_key:
            self._pad_key=pad_key_now
            self.pad.delete("all")
            for r in (95,60,30):
                self.pad.create_oval(135-r,125-r,135+r,125+r,outline="#41556b")
            self.pad.create_line(40,125,230,125,fill="#41556b")
            self.pad.create_line(135,30,135,220,fill="#41556b")
            px,py=135+95*x,125-95*y
            self.pad.create_oval(px-19,py-19,px+19,py+19,fill=self.accent,outline="")
        if self.real_mode():
            rv,rw=self.shadow.velocities(now)
            self.value.config(text="REAL feedback  v "+display(rv," m/s")+"  ω "+display(rw," rad/s"))
        else:
            self.value.config(text=f"SIM   v {v:+.2f} m/s   ω {w:+.2f} rad/s")
        if now-self.last_visual>=.1:
            self.last_visual=now
            self.draw_motion_view(now)
        if now-self.last_render >= .5:
            self.last_render=now
            self.replace_text(self.motor_text,self.motor_summary(history,now))
            self.replace_text(self.ros_text,ros_summary(self.ros_messages,now,display))
            ros_record=self.ros_messages.get(self.ros_topic.get())
            self.replace_text(self.ros_raw,json.dumps(ros_record[0],ensure_ascii=False,indent=2) if ros_record else "No JSON received for this topic.")
            self.replace_text(self.telemetry,telemetry_summary(self.messages,now,datetime.now(timezone.utc)))
            record=self.messages.get(self.raw_topic.get())
            self.replace_text(self.raw_text,json.dumps(record[0],ensure_ascii=False,indent=2) if record else "No JSON received for this topic.")
        self.root.after(30,self.tick)

if __name__=="__main__":
    import sys
    if "--self-test" in sys.argv:
        assert axes(0,0)==(0,0)
        assert abs(math.hypot(*axes(1,1))-1)<1e-9
        assert step((0,0,0),0,0,.1)==(0,0,0)
        assert abs(step((0,0,0),.2,0,1)[0]-.2)<1e-9
        print("Simulation checks passed.")
        import unittest
        from telemetry_tests import TelemetryTests
        from ros_telemetry_tests import ROSTelemetryTests
        from motor_controller_tests import MotorControllerTests
        suite=unittest.TestSuite([unittest.defaultTestLoader.loadTestsFromTestCase(cls) for cls in (TelemetryTests,ROSTelemetryTests,MotorControllerTests)])
        suite.addTests(unittest.defaultTestLoader.discover("driver_tests", pattern="test*.py"))
        result=unittest.TextTestRunner(verbosity=2).run(suite)
        sys.exit(not result.wasSuccessful())
    else:
        App(tk.Tk())
        tk.mainloop()
