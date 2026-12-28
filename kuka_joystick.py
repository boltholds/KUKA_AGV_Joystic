"""KUKA AGV desktop cockpit. Manual bench control and read-only map/telemetry."""
import json
import math
import queue
import time
import tkinter as tk
from tkinter import ttk, simpledialog, messagebox, filedialog
from bench_desktop import BenchDialog, pad_key
from bench_pulse import CHASSIS_SPEED_LIMITS
from main_bench import MainBenchSession, combined_completed
from speed_trial import SpeedTestDialog
from main_keys import PHYSICAL_KEYS, combined_action, spin_intent, motion_key
from robot_shadow import MotionShadow
from map_view import Viewport, MapState, OccupancyMap, AgvIcon, map_identifier
from dashboard import Dashboard
from nng_mapping import MappingReader, write_capture
from mapping_preview import preview_ppm, grayscale_ppm
from saved_map import SavedMap, SavedMapDialog
from mapping_panel import MappingDialog
from mission_panel import MissionDialog
from work_mode import LABELS as WORK_MODE_LABELS, reported_mode
from work_mode_panel import WorkModeDialog
from robot_errors import RobotErrorsDialog, ErrorHistory, code_text
from equipment_status import EquipmentMonitor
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
        root.title("KUKA AGV | Control station")
        root.geometry("1360x850")
        root.minsize(1040, 680)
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
        self.map_state=MapState()
        self.dashboard=Dashboard()
        self.agv_icon=AgvIcon()
        self.map_scale=100.
        self.view_snapshot=None
        self.preview_enabled=tk.BooleanVar(value=True)
        self.preview_visible=False
        self.accumulated_preview=tk.BooleanVar(value=False)
        self.saved_map_dialog=None
        self.auto_mapping_dialog=None
        self.live_exploration_dialog=None
        self.map_manager_dialog=None
        self.online_mapping_dialog=None
        self.guided_mapping_dialog=None
        self.rcm_state_dialog=None
        self.readiness_dialog=None
        self.preview_scale=35.
        self.preview_image=None
        self.diagnostics=None
        self.speed_test_dialog=None
        self.error_dialog=None
        self.error_history=ErrorHistory()
        self.equipment_monitor=EquipmentMonitor()
        self.ros_events = queue.Queue(maxsize=256)
        self.ros_generation = 0
        self.ros_reader = None
        self.nng_reader = None
        self.last_nng_reader = None
        self.nng_status = tk.StringVar(value="NNG mapping: disconnected")
        self.bench_dialog = None
        self.mapping_dialog = None
        self.mission_dialog = None
        self.work_mode_dialog = None
        self.mapping_stopped = None
        self.real_session = MainBenchSession()
        self.combined_armed=False
        self.control_mode = tk.StringVar(value="Real bench")
        self.real_verified = tk.BooleanVar(value=False)
        self.real_status = tk.StringVar(value="Not prepared — no hardware commands")
        self.real_mouse = False
        self.real_pressed = set()
        self.real_physical_key=None
        self.survey=None
        self.survey_draw_at=0.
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
        self.ssh_password_override=None
        self.ssh_host = tk.StringVar(value=settings.robot_host)
        self.ssh_user = tk.StringVar(value=settings.ssh_user)
        self.ros_ns = tk.StringVar(value=settings.ros_namespace)
        self.drag=False
        self.xy=(0.,0.)
        self.status = tk.StringVar(value="Disconnected")
        self.host = tk.StringVar(value=settings.mqtt_host)
        self.serial = tk.StringVar(value=settings.robot_id)
        del settings
        self.user = tk.StringVar()
        self.password = tk.StringVar()
        menu=tk.Menu(root)
        file_menu=tk.Menu(menu,tearoff=False)
        file_menu.add_command(label="Settings…",command=self.settings)
        file_menu.add_command(label="Diagnostics…",command=self.open_diagnostics)
        file_menu.add_command(label="Скоростной тест — запись…",command=self.open_speed_test)
        file_menu.add_command(label="Копировать журнал управления",command=self.copy_control_log)
        file_menu.add_command(label="Ошибки робота…",command=self.open_robot_errors)
        file_menu.add_command(label="Распарковка — состояние…",command=self.open_undock_status)
        file_menu.add_command(label="Состояние оборудования…",command=self.open_equipment_status)
        file_menu.add_command(label="Камеры — просмотр…",command=self.open_camera_preview)
        file_menu.add_command(label="Штатное состояние RCM…",command=self.open_rcm_state)
        file_menu.add_command(label="Готовность и согласование SLAM…",command=self.open_readiness)
        file_menu.add_command(label="Sensor Fusion (offline)…",command=self.open_sensor_fusion)
        file_menu.add_separator()
        file_menu.add_command(label="Exit",command=self.close)
        menu.add_cascade(label="Application",menu=file_menu)
        map_menu=tk.Menu(menu,tearoff=False)
        map_menu.add_command(label="Картография — начать/остановить",command=self.toggle_survey)
        map_menu.add_command(label="Сохранить диагностическую карту…",command=self.save_survey)
        map_menu.add_command(label="Сохранить SLAM-растр (ZIP)…",command=self.save_slam_preview)
        map_menu.add_command(label="SLAM — фронтиры и симуляция…",command=self.open_survey_frontiers)
        map_menu.add_command(label="Сохранить ключевые кадры JSONL…",command=self.save_survey_keyframes)
        map_menu.add_command(label="ICP — офлайн-коррекция…",command=self.open_icp_review)
        map_menu.add_command(label="Закрыть диагностическую карту",command=self.close_survey)
        map_menu.add_separator()
        map_menu.add_command(label="Mapping control…",command=self.open_mapping)
        map_menu.add_command(label="Real Mapping — диагностика…",command=self.open_readiness)
        map_menu.add_command(label="Auto Mapping (SE2 simulation)…",command=self.open_auto_mapping)
        map_menu.add_command(label="Live SLAM exploration (preview)…",command=self.open_live_exploration)
        map_menu.add_command(label="Save NNG samples…",command=self.save_nng_samples)
        map_menu.add_separator()
        map_menu.add_command(label="Open saved KUKA map (YAML/PGM)…",command=self.open_saved_map)
        map_menu.add_command(label="Map Manager (offline)…",command=self.open_map_manager)
        map_menu.add_command(label="Mappinglog — фильтр наблюдений…",command=self.open_mappinglog_review)
        map_menu.add_command(label="Онлайн-картография (просмотр)…",command=self.open_online_mapping)
        map_menu.add_command(label="Guided SLAM (план оператора)…",command=self.open_guided_mapping)
        map_menu.add_checkbutton(label="Stationary cloud accumulation",variable=self.accumulated_preview,command=self.change_preview)
        map_menu.add_command(label="Reset accumulated cloud",command=self.reset_accumulation)
        map_menu.add_command(label="Import occupancy map…",command=self.import_map)
        map_menu.add_command(label="Лидары — просмотр…",command=self.open_lidar_viewer)
        map_menu.add_command(label="Export draft waypoints…",command=self.export_waypoints)
        map_menu.add_command(label="Clear draft waypoints",command=self.clear_waypoints)
        menu.add_cascade(label="Map",menu=map_menu)
        mission_menu=tk.Menu(menu,tearoff=False)
        mission_menu.add_command(label="Route & lift tasks…",command=self.open_mission)
        mission_menu.add_command(label="Native SLAM mapping…",command=self.open_mapping)
        menu.add_cascade(label="VDA 5050",menu=mission_menu)
        root.config(menu=menu)
        top=tk.Frame(root,bg=self.bg)
        top.pack(fill="x",padx=18,pady=(12,8))
        self.label(top,"KUKA AGV",self.bg,21).pack(side="left")
        self.connect_button=ttk.Button(top,text="Connect",command=self.toggle_connection)
        self.connect_button.pack(side="right")
        self.connection_label=tk.Label(top,text="Offline",bg=self.bg,fg=self.accent,font=("Segoe UI",10),width=65,anchor="e",wraplength=460,height=2,justify="right")
        self.connection_label.pack(side="right",padx=14)
        modebar=tk.Frame(root,bg=self.panel)
        modebar.pack(fill="x",padx=18,pady=(0,8))
        self.work_mode_label=tk.Label(modebar,text=WORK_MODE_LABELS["UNKNOWN"],bg=self.panel,
                                      fg="#adb9c7",font=("Segoe UI",11,"bold"),anchor="w")
        self.work_mode_label.pack(side="left",padx=12,pady=5)
        self.work_mode_source=tk.Label(modebar,text="Нет свежего подтверждения режима",bg=self.panel,
                                       fg="#adb9c7",font=("Segoe UI",9),anchor="w")
        self.work_mode_source.pack(side="left",padx=8)
        ttk.Button(modebar,text="Смена режима…",command=self.open_work_mode).pack(side="right",padx=6,pady=3)
        body=tk.Frame(root,bg=self.bg)
        body.pack(fill="both",expand=True,padx=18,pady=(0,12))
        left=tk.Frame(body,bg=self.panel,width=300)
        left.pack(side="left",fill="y",padx=(0,8))
        left.pack_propagate(False)
        side=tk.Frame(body,bg=self.panel,width=260)
        side.pack(side="right",fill="y",padx=(8,0))
        side.pack_propagate(False)
        center=tk.Frame(body,bg=self.panel)
        center.pack(side="left",fill="both",expand=True)
        self.label(left,"Manual control",self.panel,15).pack(pady=(13,6))
        self.control_select=ttk.Combobox(left,textvariable=self.control_mode,values=("Real all","Real bench","Real tray","Real lift"),state="readonly",width=20)
        self.control_select.pack(pady=3)
        self.control_select.bind("<<ComboboxSelected>>",self.control_changed)
        self.input_hint=self.label(left,"WASD — шасси; Q/E — разворот",self.panel,10)
        self.input_hint.pack()
        speed_panel=tk.Frame(left,bg=self.panel)
        speed_panel.pack(fill="x",padx=12,pady=(5,0))
        self.bench_speed_vars=[]
        self.bench_speed_text=[]
        self.bench_speed_sliders=[]
        self.bench_speed_state=None
        for index,(name,unit,initial) in enumerate(zip(
                ("Линейная","Угловая"),("м/с","рад/с"),self.real_session.speeds)):
            row=tk.Frame(speed_panel,bg=self.panel)
            row.pack(fill="x")
            var=tk.DoubleVar(value=initial)
            label=tk.StringVar(value=f"{initial:.3f} {unit}")
            self.bench_speed_vars.append(var)
            self.bench_speed_text.append(label)
            tk.Label(row,text=name,bg=self.panel,fg=self.fg,width=10,anchor="w").pack(side="left")
            slider=ttk.Scale(row,from_=.01,to=CHASSIS_SPEED_LIMITS[index],variable=var,orient="horizontal",
                             command=lambda value,i=index:self.change_bench_speed(i,value))
            slider.pack(side="left",fill="x",expand=True)
            self.bench_speed_sliders.append(slider)
            tk.Label(row,textvariable=label,bg=self.panel,fg=self.accent,width=12,anchor="e").pack(side="right")
        self.real_panel=tk.Frame(left,bg=self.panel)
        self.real_check=ttk.Checkbutton(self.real_panel,variable=self.real_verified,text="Restrained stand / guards / E-stop",command=self.real_check_changed)
        self.real_check.pack()
        self.real_prepare=ttk.Button(self.real_panel,text="Prepare real robot",command=self.prepare_real)
        self.real_prepare.pack(pady=5)
        tk.Label(self.real_panel,textvariable=self.real_status,bg=self.panel,fg="#f3b568",width=36,height=4,wraplength=275,justify="center").pack()
        self.real_panel.pack(pady=6)
        self.pad=tk.Canvas(left,width=270,height=250,bg=self.panel,highlightthickness=0,takefocus=True)
        self.pad.pack(pady=4)
        self.pad.bind("<ButtonPress-1>",self.press)
        self.pad.bind("<B1-Motion>",self.move)
        root.bind("<ButtonRelease-1>",self.release)
        self.pad.bind("<Leave>",lambda e:self.release(e))
        self.value=self.label(left,"",self.panel,11,self.accent)
        self.value.configure(width=30,height=2,wraplength=275)
        self.value.pack()
        self.motor_state=self.label(left,"",self.panel,10)
        self.motor_state.pack()
        ttk.Button(left,text="Clear input (not hardware stop)",command=self.clear_input).pack(pady=8)
        ttk.Button(left,text="Bench pulse…",command=self.open_bench).pack()
        self.label(left,"Hold to request; lift is a full cycle.",self.panel,9).pack(pady=5)
        mapbar=tk.Frame(center,bg=self.panel)
        mapbar.pack(fill="x",padx=12,pady=9)
        self.label(mapbar,"Navigation",self.panel,15).pack(side="left")
        ttk.Button(mapbar,text="−",width=3,command=lambda:self.zoom(.8)).pack(side="right")
        ttk.Button(mapbar,text="+",width=3,command=lambda:self.zoom(1.25)).pack(side="right")
        ttk.Button(mapbar,text="Mapping…",command=self.open_mapping).pack(side="right",padx=4)
        self.survey_button=ttk.Button(mapbar,text="Картография",command=self.toggle_survey)
        self.survey_button.pack(side="right",padx=4)
        ttk.Checkbutton(mapbar,text="SLAM preview",variable=self.preview_enabled,command=self.change_preview).pack(side="right",padx=8)
        self.map=tk.Canvas(center,bg="#111e29",highlightthickness=0,takefocus=True)
        self.map.pack(fill="both",expand=True,padx=10,pady=(0,8))
        self.map.bind("<Button-1>",self.add_waypoint)
        self.map.bind("<MouseWheel>",lambda e:self.zoom(1.2 if e.delta>0 else 1/1.2))
        self.map_status=tk.StringVar(value="Waiting for localized robot pose")
        self.map_hint=tk.StringVar(value="Click map to add local draft points · never dispatches a task")
        tk.Label(center,textvariable=self.map_hint,bg=self.panel,fg=self.fg,font=("Segoe UI",10)).pack(pady=(0,3))
        tk.Label(center,textvariable=self.map_status,bg=self.panel,fg=self.accent,anchor="w",wraplength=500,height=2,justify="left").pack(fill="x",padx=12,pady=(0,9))
        tk.Label(center,textvariable=self.nng_status,bg=self.panel,fg=self.accent,anchor="w",height=2,wraplength=500,justify="left").pack(fill="x",padx=12,pady=(0,5))
        self.label(side,"Live telemetry",self.panel,15).pack(pady=(13,4))
        self.label(side,"ROS 2 · last 30 seconds",self.panel,9).pack()
        self.telemetry_canvas=tk.Canvas(side,bg=self.panel,highlightthickness=0)
        self.telemetry_canvas.pack(fill="both",expand=True,padx=8,pady=6)
        self.health_label=tk.Label(side,text="No recent data",bg=self.panel,fg=self.fg,justify="left",anchor="w",wraplength=235,height=4)
        self.health_label.pack(fill="x",padx=12,pady=(0,4))
        ttk.Button(side,text="Распарковка — состояние…",command=self.open_undock_status).pack(fill="x",padx=12,pady=(0,4))
        ttk.Button(side,text="Ошибки робота…",command=self.open_robot_errors).pack(fill="x",padx=12,pady=(0,8))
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

    def toggle_connection(self):
        dialog=getattr(self,"mapping_dialog",None)
        if dialog and dialog.window.winfo_exists():
            self.ros_status.set("Close the Mapping window before changing the connection")
            return
        if self.real_session.busy or (self.bench_dialog and self.bench_dialog.window.winfo_exists() and self.bench_dialog.busy):
            self.clear_input()
            self.ros_status.set("Wait for the remote session to finish before disconnecting")
            return
        if self.ros_reader is not None or self.client is not None or self.nng_reader is not None:
            self.clear_input()
            self.real_verified.set(False)
            self.disconnect_ros()
            self.disconnect()
            self.disconnect_nng()
        else:
            self.connect_nng()
            self.connect_ros()
            self.connect()

    def connect_nng(self):
        self.disconnect_nng()
        self.last_nng_reader = None
        try:
            reader = MappingReader(self.ssh_host.get())
            reader.start()
            self.nng_reader = self.last_nng_reader = reader
            self.nng_status.set("NNG mapping: connecting")
        except (ValueError, RuntimeError) as exc:
            self.nng_status.set("NNG mapping: " + str(exc))

    def disconnect_nng(self):
        if self.nng_reader is not None:
            self.nng_reader.close()
            self.nng_reader = None
        self.nng_status.set("NNG mapping: disconnected")

    def nng_summary(self, now):
        reader = self.nng_reader
        if reader is None:
            return self.nng_status.get()
        data = reader.status(now)
        age = "—" if data["age"] is None else f'{data["age"]:.1f}s'
        return (f'NNG mapping: {data["state"]} · {data["frames"]} frames · last {age}'
                + f' · {data["decoded_frames"]} decoded · {data["grid_frames"]} grid' if data["frames"] else
                f'NNG mapping: {data["state"]} · {data["endpoint"]}')

    def save_nng_samples(self):
        if self.real_session.busy or (self.bench_dialog and self.bench_dialog.window.winfo_exists() and self.bench_dialog.busy):
            messagebox.showinfo("NNG samples","Finish the active bench session first.",parent=self.root)
            return
        self.clear_input()
        self.real_verified.set(False)
        reader = self.last_nng_reader
        samples = reader.samples() if reader else ()
        if not samples:
            messagebox.showinfo("NNG samples","No frames received yet. Connect while mapping is active.",parent=self.root)
            return
        path = filedialog.asksaveasfilename(parent=self.root,initialfile="kuka_mapping_samples.zip",defaultextension=".zip",filetypes=[("ZIP archive","*.zip")])
        if path:
            try:
                write_capture(path,reader.address,samples)
            except (OSError,ValueError) as exc:
                messagebox.showerror("NNG samples",str(exc),parent=self.root)

    def settings(self):
        if self.real_session.busy or self.ros_reader is not None or self.client is not None or self.nng_reader is not None or (self.bench_dialog and self.bench_dialog.window.winfo_exists()):
            messagebox.showinfo("Settings","Disconnect and close the bench window before changing the target.",parent=self.root)
            return
        self.clear_input()
        self.real_verified.set(False)
        window=tk.Toplevel(self.root)
        window.title("Settings")
        window.transient(self.root); window.grab_set()
        body=ttk.Frame(window,padding=18); body.pack(fill="both",expand=True)
        fields=[]
        for label,target,secret in (("Robot SSH host",self.ssh_host,False),("SSH user",self.ssh_user,False),("ROS namespace",self.ros_ns,False),("Robot ID",self.serial,False),("MQTT broker",self.host,False),("MQTT username",self.user,False),("MQTT password",self.password,True)):
            var=tk.StringVar(window,value=target.get())
            ttk.Label(body,text=label).pack(anchor="w")
            ttk.Entry(body,textvariable=var,width=38,show="*" if secret else "").pack(fill="x",pady=(0,7))
            fields.append((target,var))
        ttk.Label(body,text="SSH password (optional session override)").pack(anchor="w")
        ssh_password=tk.StringVar(window)
        ttk.Entry(body,textvariable=ssh_password,show="*",width=38).pack(fill="x")
        ttk.Label(body,text="Leave blank to use .env or prompt. Never saved to disk.",wraplength=350).pack(anchor="w",pady=4)
        def apply():
            if self.real_session.busy or self.ros_reader is not None or self.client is not None or self.nng_reader is not None:
                return
            for target,var in fields: target.set(var.get())
            selected=(self.ssh_host.get().strip(),self.ssh_user.get().strip(),self.ros_ns.get().strip())
            self.ssh_password_override=(selected,ssh_password.get()) if ssh_password.get() else None
            self.last_nng_reader = None
            self.map_state.disconnect(clear_map=True); self.dashboard.reset()
            window.destroy()
        ttk.Button(body,text="Apply",command=apply).pack(side="right",pady=8)
        ttk.Button(body,text="Cancel",command=window.destroy).pack(side="right",padx=6)
    
    def open_lidar_viewer(self):
        if self.survey is not None and self.survey.reader_thread.is_alive():
            messagebox.showinfo("LiDAR","Сначала остановите запись карты.",parent=self.root)
            return
        from lidar_viewer import open_station_lidar
        open_station_lidar(self)

    def open_camera_preview(self):
        dialog=getattr(self,"camera_preview_dialog",None)
        if dialog and dialog.window.winfo_exists():
            dialog.window.lift()
            return
        if self.real_session.busy or getattr(self,"combined_armed",False):
            messagebox.showinfo("Камеры","Сначала завершите испытание движения.",parent=self.root)
            return
        from camera_preview import CameraPreview
        self.camera_preview_dialog=CameraPreview(self)

    def open_equipment_status(self):
        self.open_robot_errors()
        self.error_dialog.show_equipment()

    def open_readiness(self):
        dialog=self.readiness_dialog
        if dialog and dialog.window.winfo_exists():
            dialog.window.lift()
            return
        if self.real_session.busy or self.combined_armed or any(d and d.window.winfo_exists() for d in
                (self.bench_dialog,self.mapping_dialog,self.mission_dialog,self.work_mode_dialog,
                 self.saved_map_dialog,self.auto_mapping_dialog,self.live_exploration_dialog,
                 self.map_manager_dialog,self.online_mapping_dialog,self.guided_mapping_dialog,self.rcm_state_dialog)):
            messagebox.showinfo("Готовность","Закройте активные окна управления.",parent=self.root)
            return
        self.clear_input()
        self.real_verified.set(False)
        from readiness_panel import ReadinessDialog
        try:
            self.readiness_dialog=ReadinessDialog(self)
        except ValueError as exc:
            messagebox.showerror("Готовность",str(exc),parent=self.root)

    def open_rcm_state(self):
        dialog=self.rcm_state_dialog
        if dialog and dialog.window.winfo_exists():
            dialog.window.lift()
            return
        if self.real_session.busy or self.combined_armed or any(d and d.window.winfo_exists() for d in
                (self.bench_dialog,self.mapping_dialog,self.mission_dialog,self.work_mode_dialog,
                 self.saved_map_dialog,self.auto_mapping_dialog,self.live_exploration_dialog,
                 self.map_manager_dialog,self.online_mapping_dialog,self.guided_mapping_dialog)):
            messagebox.showinfo("RCM","Закройте активные окна управления.",parent=self.root)
            return
        self.clear_input()
        self.real_verified.set(False)
        from rcm_state_panel import RCMStateDialog
        try:
            self.rcm_state_dialog=RCMStateDialog(self.root,self.ssh_host.get())
        except ValueError as exc:
            messagebox.showerror("RCM",str(exc),parent=self.root)

    def open_undock_status(self):
        dialog=getattr(self,"undock_dialog",None)
        if dialog and dialog.window.winfo_exists():
            dialog.window.lift()
            return
        self.clear_input()
        self.real_verified.set(False)
        from undock_status import UndockDialog
        self.undock_dialog=UndockDialog(self)

    def open_robot_errors(self):
        self.clear_input()
        self.real_verified.set(False)
        if self.error_dialog and self.error_dialog.window.winfo_exists():
            self.error_dialog.window.lift()
            return
        self.error_dialog=RobotErrorsDialog(self)
        self.error_dialog.update(time.monotonic())

    def open_speed_test(self):
        if self.speed_test_dialog and self.speed_test_dialog.window.winfo_exists():
            self.speed_test_dialog.window.lift()
            return
        self.speed_test_dialog=SpeedTestDialog(self.root)

    def open_diagnostics(self):
        self.clear_input()
        if self.diagnostics and self.diagnostics.winfo_exists():
            self.diagnostics.lift(); return
        w=tk.Toplevel(self.root); self.diagnostics=w
        w.title("Diagnostics"); w.geometry("800x620")
        notebook=ttk.Notebook(w); notebook.pack(fill="both",expand=True,padx=8,pady=8)
        for label,attr in (("Control log","motor_text"),("ROS state","ros_text"),("ROS JSON","ros_raw"),("VDA state","telemetry"),("VDA JSON","raw_text"),("NNG mapping","nng_text")):
            tab=ttk.Frame(notebook); notebook.add(tab,text=label)
            if attr in ("ros_raw","raw_text"):
                bar=ttk.Frame(tab); bar.pack(fill="x")
                var=tk.StringVar(value="status" if attr=="ros_raw" else "state")
                setattr(self,"ros_topic" if attr=="ros_raw" else "raw_topic",var)
                ttk.Combobox(bar,textvariable=var,values=list(ROS_TOPICS) if attr=="ros_raw" else TOPICS,state="readonly").pack(side="left")
                ttk.Button(bar,text="Copy JSON",command=self.copy_ros_json if attr=="ros_raw" else self.copy_json).pack(side="right")
            if attr=="nng_text":
                ttk.Button(tab,text="Save NNG samples…",command=self.save_nng_samples).pack(anchor="e")
            if attr=="motor_text":
                ttk.Button(tab,text="Copy control log",command=self.copy_control_log).pack(anchor="e")
            setattr(self,attr,self.text_view(tab))
        self.rendered.clear()

    def change_preview(self):
        self.clear_input()
        self.real_verified.set(False)
        self._map_key=None
        self.view_snapshot=None

    def zoom(self, factor):
        if self.preview_visible:
            self.preview_scale=min(500.,max(15.,self.preview_scale*factor))
        else:
            self.map_scale=min(500.,max(15.,self.map_scale*factor))
        self._map_key=None
        self.view_snapshot=None

    def reset_accumulation(self):
        self.clear_input()
        self.real_verified.set(False)
        if self.nng_reader: self.nng_reader.reset_accumulation()
        self._map_key=None

    def open_auto_mapping(self):
        dialog=self.auto_mapping_dialog
        if dialog and dialog.window.winfo_exists():
            dialog.window.lift()
            return
        if self.real_session.busy or self.combined_armed or any(d and d.window.winfo_exists() for d in
                (self.bench_dialog,self.mapping_dialog,self.mission_dialog,self.work_mode_dialog,self.saved_map_dialog,self.live_exploration_dialog)):
            messagebox.showinfo("Auto Mapping","Close active control windows first.",parent=self.root)
            return
        self.clear_input()
        self.real_verified.set(False)
        from auto_mapping_panel import AutoMappingDialog
        self.auto_mapping_dialog=AutoMappingDialog(self.root,lambda:dict(self.ros_messages))

    def open_live_exploration(self):
        dialog=self.live_exploration_dialog
        if dialog and dialog.window.winfo_exists():
            dialog.window.lift()
            return
        if self.real_session.busy or self.combined_armed or any(d and d.window.winfo_exists() for d in
                (self.bench_dialog,self.mapping_dialog,self.mission_dialog,self.work_mode_dialog,
                 self.saved_map_dialog,self.auto_mapping_dialog)):
            messagebox.showinfo("Live SLAM","Close active control windows first.",parent=self.root)
            return
        self.clear_input()
        self.real_verified.set(False)
        from live_exploration_panel import LiveExplorationDialog
        self.live_exploration_dialog=LiveExplorationDialog(self.root,lambda:self.nng_reader)

    def open_map_manager(self):
        dialog=self.map_manager_dialog
        if dialog and dialog.window.winfo_exists():
            dialog.window.lift()
            return
        if self.real_session.busy or self.combined_armed or any(d and d.window.winfo_exists() for d in
                (self.bench_dialog,self.mapping_dialog,self.mission_dialog,self.work_mode_dialog,
                 self.saved_map_dialog,self.auto_mapping_dialog,self.live_exploration_dialog)):
            messagebox.showinfo("Map Manager","Close active control windows first.",parent=self.root)
            return
        self.clear_input()
        self.real_verified.set(False)
        try:
            from map_manager_panel import MapManagerDialog
        except ImportError:
            messagebox.showerror("Map Manager","Install requirements.txt (numpy is required).",parent=self.root)
            return
        self.map_manager_dialog=MapManagerDialog(self.root)

    def toggle_survey(self):
        if self.survey is not None and not self.survey.stop_event.is_set():
            self.survey.stop()
            self.survey_button.configure(text="Картография")
            return
        if self.real_session.busy or self.combined_armed or any(d and d.window.winfo_exists() for d in
                (self.bench_dialog,self.mapping_dialog,self.mission_dialog,self.work_mode_dialog,
                 getattr(self,"_lidar_viewer",None),self.online_mapping_dialog,self.guided_mapping_dialog)):
            messagebox.showinfo("Картография","Завершите активную сессию управления и закройте другие окна.",parent=self.root)
            return
        if self.survey is not None:
            messagebox.showinfo("Картография","Сохраните или закройте предыдущую запись перед началом новой.",parent=self.root)
            return
        reader=self.connected_reader()
        if reader is None:
            messagebox.showinfo("Картография","Подключите ROS 2 / SSH.",parent=self.root)
            return
        self.clear_input()
        self.real_verified.set(False)
        from live_survey import LiveSurvey
        self.survey=LiveSurvey(reader)
        self.survey_button.configure(text="Стоп записи")
        self.preview_visible=True
        self.view_snapshot=None
        self.survey_draw_at=0.
        self._map_key=None

    def open_survey_frontiers(self):
        if self.survey is None or self.real_session.busy or self.combined_armed:
            messagebox.showinfo("SLAM","Нужна запись картографии и завершённая сессия управления.",parent=self.root); return
        existing=getattr(self,"survey_frontier_dialog",None)
        if existing and existing.window.winfo_exists():
            existing.window.lift(); return
        survey=self.survey
        snapshot=survey.snapshot()
        if not snapshot.get("occupancy"):
            messagebox.showinfo("SLAM","Нет SLAM-растра.",parent=self.root); return
        from survey_frontier_panel import SurveyFrontierDialog
        try:
            def source():
                if self.survey is not survey: return None,False
                return survey.snapshot(),not survey.stop_event.is_set() or survey.worker.is_alive()
            self.survey_frontier_dialog=SurveyFrontierDialog(self.root,snapshot,source if not survey.stop_event.is_set() or survey.worker.is_alive() else None)
        except ValueError as exc:
            messagebox.showerror("SLAM",str(exc),parent=self.root)

    def save_slam_preview(self):
        if self.survey is None or self.real_session.busy or self.combined_armed:
            return
        if not self.survey.stop_event.is_set() or self.survey.worker.is_alive():
            messagebox.showinfo("SLAM","Сначала остановите запись.",parent=self.root); return
        snapshot=self.survey.snapshot()
        if not snapshot.get("occupancy"):
            messagebox.showinfo("SLAM","Нет совмещённых сканов.",parent=self.root); return
        path=filedialog.asksaveasfilename(parent=self.root,initialfile="survey.slam.zip",defaultextension=".zip",filetypes=[("SLAM preview ZIP","*.zip")])
        if path:
            from live_slam import save_preview
            try:
                save_preview(path,snapshot)
            except (OSError,ValueError) as exc:
                messagebox.showerror("SLAM",str(exc),parent=self.root)

    def save_survey_keyframes(self):
        if self.survey is None or self.real_session.busy or self.combined_armed:
            return
        if not self.survey.stop_event.is_set() or self.survey.worker.is_alive():
            messagebox.showinfo("Картография","Сначала остановите запись.",parent=self.root); return
        snapshot=self.survey.snapshot()
        if not snapshot.get("keyframes"):
            messagebox.showinfo("Картография","Нет ключевых кадров: начните новую запись.",parent=self.root); return
        path=filedialog.asksaveasfilename(parent=self.root,initialfile="survey.scanlog.jsonl",defaultextension=".jsonl",filetypes=[("LiDAR JSONL","*.jsonl")])
        if not path: return
        try:
            self.survey.save_keyframes(path)
            messagebox.showinfo("Картография",f"Сохранено {snapshot['keyframes']} ключевых кадров"+(" (лимит записи; только начало)" if snapshot.get("keyframes_truncated") else ""),parent=self.root)
        except (OSError,ValueError,RuntimeError) as exc:
            messagebox.showerror("Картография",str(exc),parent=self.root)

    def open_icp_review(self):
        if self.real_session.busy or self.combined_armed:
            messagebox.showinfo("ICP","Завершите управление перед офлайн-анализом.",parent=self.root); return
        from icp_review_panel import ICPReviewDialog
        ICPReviewDialog(self.root)

    def save_survey(self):
        if self.survey is None or self.real_session.busy or self.combined_armed:
            return
        if not self.survey.stop_event.is_set() or self.survey.worker.is_alive():
            messagebox.showinfo("Картография","Сначала остановите запись и дождитесь её завершения.",parent=self.root)
            return
        snapshot=self.survey.snapshot()
        if not snapshot["cells"]:
            messagebox.showinfo("Картография","Нет записанных отражений.",parent=self.root)
            return
        path=filedialog.asksaveasfilename(parent=self.root,initialfile="survey.diagnostic.json",
                                         defaultextension=".json",filetypes=[("Diagnostic JSON","*.json")])
        if path:
            from live_survey import save_snapshot
            try:
                save_snapshot(path,snapshot)
            except (OSError,ValueError) as exc:
                messagebox.showerror("Картография",str(exc),parent=self.root)

    def close_survey(self):
        if self.survey is None or self.real_session.busy or self.combined_armed:
            return
        if self.survey.reader_thread.is_alive() or self.survey.worker.is_alive():
            self.survey.stop()
            messagebox.showinfo("Картография","Дождитесь остановки записи.",parent=self.root)
            return
        if not messagebox.askokcancel("Картография","Закрыть запись? Несохранённые данные будут потеряны.",parent=self.root):
            return
        self.survey.stop()
        self.survey=None
        self.preview_visible=False
        self.view_snapshot=None
        self.survey_button.configure(text="Картография")
        self._map_key=None

    def open_mappinglog_review(self):
        if self.real_session.busy or self.combined_armed or any(d and d.window.winfo_exists() for d in
                (self.bench_dialog,self.mapping_dialog,self.mission_dialog,self.work_mode_dialog,
                 self.saved_map_dialog,self.auto_mapping_dialog,self.live_exploration_dialog,self.map_manager_dialog,
                 self.online_mapping_dialog,self.guided_mapping_dialog)):
            messagebox.showinfo("Mappinglog","Закройте активные окна управления.",parent=self.root)
            return
        self.clear_input()
        self.real_verified.set(False)
        from mappinglog_review_panel import MappinglogReviewDialog
        MappinglogReviewDialog(self.root)

    def open_online_mapping(self):
        dialog=self.online_mapping_dialog
        if dialog and dialog.window.winfo_exists():
            dialog.window.lift()
            return
        if self.real_session.busy or self.combined_armed or any(d and d.window.winfo_exists() for d in
                (self.bench_dialog,self.mapping_dialog,self.mission_dialog,self.work_mode_dialog,
                 self.saved_map_dialog,self.auto_mapping_dialog,self.live_exploration_dialog,self.map_manager_dialog)):
            messagebox.showinfo("Онлайн-картография","Закройте активные окна управления.",parent=self.root)
            return
        self.clear_input()
        self.real_verified.set(False)
        try:
            from online_mapping_panel import OnlineMappingDialog
        except ImportError:
            messagebox.showerror("Онлайн-картография","Установите requirements.txt (numpy).",parent=self.root)
            return
        self.online_mapping_dialog=OnlineMappingDialog(self.root,lambda:self.nng_reader)

    def open_guided_mapping(self):
        dialog=self.guided_mapping_dialog
        if dialog and dialog.window.winfo_exists():
            dialog.window.lift()
            return
        if self.real_session.busy or self.combined_armed or any(d and d.window.winfo_exists() for d in
                (self.bench_dialog,self.mapping_dialog,self.mission_dialog,self.work_mode_dialog,
                 self.saved_map_dialog,self.auto_mapping_dialog,self.live_exploration_dialog,
                 self.map_manager_dialog,self.online_mapping_dialog)):
            messagebox.showinfo("Guided SLAM","Закройте активные окна управления.",parent=self.root)
            return
        self.clear_input()
        self.real_verified.set(False)
        try:
            from guided_mapping_panel import GuidedMappingDialog
        except ImportError:
            messagebox.showerror("Guided SLAM","Установите requirements.txt (numpy).",parent=self.root)
            return
        self.guided_mapping_dialog=GuidedMappingDialog(self.root,lambda:self.nng_reader)

    def open_sensor_fusion(self):
        if self.real_session.busy or any(d and d.window.winfo_exists() for d in
                (self.bench_dialog,self.mapping_dialog,self.mission_dialog,self.work_mode_dialog,self.saved_map_dialog)):
            messagebox.showinfo("Sensor Fusion","Close active control windows first.",parent=self.root)
            return
        self.clear_input()
        self.real_verified.set(False)
        try:
            from sensor_fusion_panel import SensorFusionDialog
        except ImportError:
            messagebox.showerror("Sensor Fusion","Install requirements.txt (numpy is required).",parent=self.root)
            return
        SensorFusionDialog(self)

    def open_saved_map(self):
        dialog=self.saved_map_dialog
        if dialog and dialog.window.winfo_exists():
            dialog.window.lift()
            return
        if self.real_session.busy or any(d and d.window.winfo_exists() for d in
                (self.bench_dialog,self.mapping_dialog,self.mission_dialog,self.work_mode_dialog)):
            messagebox.showinfo("Saved map","Close active control windows first.",parent=self.root)
            return
        self.clear_input()
        self.real_verified.set(False)
        path=filedialog.askopenfilename(parent=self.root,filetypes=[("KUKA map YAML","*.yaml")])
        if path:
            try: self.saved_map_dialog=SavedMapDialog(self,SavedMap.load(path))
            except (ValueError,OSError,TypeError) as exc: messagebox.showerror("Saved map",str(exc),parent=self.root)

    def import_map(self):
        self.clear_input()
        path=filedialog.askopenfilename(parent=self.root,filetypes=[("Occupancy JSON","*.json")])
        if path:
            try: self.map_state.grid=OccupancyMap.load(path)
            except (ValueError,OSError) as exc: messagebox.showerror("Map import",str(exc),parent=self.root)
            self._map_key=None

    def clear_waypoints(self):
        self.clear_input(); self.map_state.waypoints.clear(); self._map_key=None

    def add_waypoint(self,event):
        self.map.focus_set()
        self.clear_input()
        self.real_verified.set(False)
        if self.preview_visible or self.survey is not None:
            self.map_status.set("SLAM preview only — draft points disabled in this frame")
            return
        now=time.monotonic()
        pose=self.shadow.mapped_pose(now)
        map_id=map_identifier(self.ros_messages,now)
        # Match the frame actually visible when clicked; do not use stale pose/map.
        view=self.view_snapshot
        if pose is None or map_id!=self.map_state.map_id or view is None or (view.width,view.height)!=(self.map.winfo_width(),self.map.winfo_height()):
            self.map_status.set("Wait for a live localized map frame before adding a draft point")
            return
        if self.map_state.add_waypoint(view,event.x,event.y):
            self._map_key=None

    def export_waypoints(self):
        self.clear_input()
        if not self.map_state.map_id or not self.map_state.waypoints: return
        path=filedialog.asksaveasfilename(parent=self.root,defaultextension=".json",filetypes=[("JSON","*.json")])
        if path:
            try:
                from pathlib import Path
                Path(path).write_text(json.dumps({"map_id":self.map_state.map_id,"draft":True,"waypoints":[{"x":x,"y":y} for x,y in self.map_state.waypoints]},indent=2),encoding="utf-8")
            except OSError as exc: messagebox.showerror("Export",str(exc),parent=self.root)

    def current_work_mode(self):
        return reported_mode(self.ros_messages,self.messages,self.serial.get().strip(),
                             time.monotonic(),datetime.now(timezone.utc))

    def open_work_mode(self):
        dialog=self.work_mode_dialog
        if dialog and dialog.window.winfo_exists():
            dialog.window.lift()
            return
        if self.real_session.busy or any(d and d.window.winfo_exists() for d in
                (self.bench_dialog,self.mapping_dialog,self.mission_dialog)):
            messagebox.showinfo("Смена режима","Завершите текущую операцию и закройте её окно.",parent=self.root)
            return
        self.clear_input()
        self.real_verified.set(False)
        self.work_mode_dialog=WorkModeDialog(self)

    def open_mission(self):
        dialog=self.mission_dialog
        if dialog and dialog.window.winfo_exists():
            dialog.window.lift()
            return
        if self.real_session.busy or (self.bench_dialog and self.bench_dialog.window.winfo_exists()) or (self.mapping_dialog and self.mapping_dialog.window.winfo_exists()):
            messagebox.showinfo("VDA mission","Finish and close the bench or mapping session first.",parent=self.root)
            return
        self.clear_input()
        self.real_verified.set(False)
        self.mission_dialog=MissionDialog(self)

    def open_mapping(self):
        dialog=self.mapping_dialog
        if dialog and dialog.window.winfo_exists():
            dialog.window.lift()
            return
        if self.real_session.busy or (self.bench_dialog and self.bench_dialog.window.winfo_exists()):
            messagebox.showinfo("Mapping","Finish and close the manual bench session first.",parent=self.root)
            return
        reader=self.connected_reader()
        if reader is None:
            messagebox.showinfo("Mapping","Connect ROS 2 first.",parent=self.root)
            return
        self.clear_input()
        self.real_verified.set(False)
        self.mapping_dialog=MappingDialog(self,reader)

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
            override=getattr(self,"ssh_password_override",None)
            password=override[1] if override is not None and override[0]==(host,user,ns) else load_connection_settings().password_for(host,user,ns)
        except RuntimeError as exc:
            self.ros_status.set(str(exc))
            return
        if password is None:
            password=simpledialog.askstring("Robot SSH", "SSH password (blank for existing key / agent):",show="*",parent=self.root)
            if password is None:
                return
        self.start_ros_reader(host,user,ns,password)
        self.ssh_password_override=None

    def start_ros_reader(self,host,user,ns,password):
        self.disconnect_ros()
        self.shadow.reset()
        g=self.ros_generation
        def offer(kind,payload):
            try: self.ros_events.put_nowait((g,kind,payload))
            except queue.Full: pass
        self.ros_reader=SSHReader(host,user,password,ns,offer)
        self.ros_status.set("Connecting SSH…")
        self.ros_reader.start()

    def disconnect_ros(self):
        if self.speed_test_dialog and self.speed_test_dialog.window.winfo_exists():
            self.speed_test_dialog.stop("ROS отключён")
        if self.survey is not None:
            self.survey.stop()
            self.survey_button.configure(text="Картография")
        lidar=getattr(self,"_lidar_viewer",None)
        if lidar and lidar.window.winfo_exists():
            lidar.close()
        self._lidar_viewer=None
        dialog=getattr(self,"camera_preview_dialog",None)
        if dialog and dialog.window.winfo_exists():
            dialog.close()
        self.camera_preview_dialog=None
        self.mapping_stopped=None
        if self.real_session.busy or getattr(self,"combined_armed",False):
            self.clear_input()
        if self.bench_dialog and self.bench_dialog.window.winfo_exists() and self.bench_dialog.busy:
            self.bench_dialog.end_hold(); self.bench_dialog.cancel.set()
        self.ros_generation+=1
        if self.ros_reader:
            self.ros_reader.close()
            self.ros_reader=None
        self.ros_messages.clear()
        if hasattr(self, "error_history"): self.error_history.reset()
        if hasattr(self, "equipment_monitor"): self.equipment_monitor.reset()
        self.shadow.disconnect()
        self.map_state.disconnect()
        self.dashboard.reset()
        self.ros_status.set("ROS 2 disconnected")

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
        self.input_hint.config(text="WASD — шасси; Q/E — разворот на месте; ← → платформа; ↑ ↓ подъём" if self.combined_mode() else "↑/↓ — full cycle, release cannot stop" if self.lift_mode() else "←/→ — one short jog" if self.tray_mode() else "Hold WASD/QE or drag pad")
        self.real_check.configure(text="Unloaded stand / clear area / E-stop" if self.combined_mode() else "Unloaded lift / clear area / E-stop" if self.lift_mode() else "Free tray / stand / E-stop" if self.tray_mode() else "Restrained stand / guards / E-stop")
        self.real_status.set("Not prepared — no hardware commands")

    def real_check_changed(self):
        if not self.real_verified.get() and (self.real_session.busy or getattr(self,"combined_armed",False)):
            self.clear_input()

    def bench_speed_locked(self):
        return (self.real_session.busy or self.combined_armed
                or self.control_mode.get() not in ("Real bench","Real all")
                or bool(self.bench_dialog and self.bench_dialog.window.winfo_exists()))

    def change_bench_speed(self,index,value):
        # The slider sets the next session profile only. No command is sent here.
        old=self.real_session.speeds
        try:
            if not self.bench_speed_locked():
                requested=list(old)
                requested[index]=round(float(value),3)
                if tuple(requested)!=old:
                    self.real_session.configure_speeds(*requested)
                    self.real_verified.set(False)
                    self.real_status.set("Скорость изменена — подтвердите условия заново")
        except (ValueError,RuntimeError,OverflowError):
            pass
        for i,speed in enumerate(self.real_session.speeds):
            # Setting a Tk variable directly does not invoke ttk.Scale.command.
            self.bench_speed_vars[i].set(speed)
            self.bench_speed_text[i].set(f"{speed:.3f} "+("м/с" if i==0 else "рад/с"))

    def refresh_bench_speed_controls(self):
        state="disabled" if self.bench_speed_locked() else "normal"
        if state!=self.bench_speed_state:
            for slider in self.bench_speed_sliders:
                slider.configure(state=state)
            self.bench_speed_state=state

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
                    "WASD/Q/E: held chassis. Left/Right: bounded tray hold test. Up/Down: one full lift cycle. "
                    "Lift cannot be cancelled by release, app close or SSH loss.\n\n"
                    "Confirm approved unloaded stand, free wheels and tray, clear pinch points, "
                    "local operator and hardware E-stop. Do not use another controller.",
                    parent=self.root):
                return
            if any(physical_hold_state(k,False) is not False for k in PHYSICAL_KEYS):
                self.real_status.set("Release all motion keys before preparing")
                return
            self.clear_input()
            self.real_pressed.clear()
            self.combined_armed=True
            self.pad.focus_set()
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
            if self.drag or getattr(self,"combined_armed",False) or getattr(self,"keys",None):
                self.clear_input()

    def clear_input(self):
        self.combined_armed=False
        self.real_physical_key=None
        self.drag=False; self.xy=(0.,0.)
        self.real_mouse=False
        self.real_session.clear_pending()
        if self.real_session.busy:
            self.real_session.stop()
    def release_real_input(self):
        self.drag=False; self.real_mouse=False; self.xy=(0.,0.)
        self.real_physical_key=None
        self.real_session.release()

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
    def release(self,e=None):
        if self.drag:
            if self.real_mode():
                self.release_real_input()
            else:
                self.clear_input()
    def combined_keydown(self,key,fresh,widget):
        """One channel at a time; first key selects axis, fresh press starts it."""
        mode,wire=combined_action(key)
        if mode is None or not fresh or widget is not self.pad:
            return
        if not self.combined_armed or not self.real_verified.get() or safe_focus_get(self.root) is not self.pad:
            return
        session=self.real_session
        if session.busy and session.go.is_set():
            if session.mode!='lift_cycle' and session.active_key and key!=self.real_physical_key:
                self.release_real_input()
            return  # no queued cross-axis intent
        if not physical_hold(key,False) or any(physical_hold_state(k,False) is not False for k in PHYSICAL_KEYS if k!=key):
            return
        if session.busy:
            if session.mode==mode and session.ready():
                if session.begin(wire,True): self.real_physical_key=key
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

    def log_spin_key(self,e,key):
        session=self.real_session
        focus=safe_focus_get(self.root) is self.pad and e.widget is self.pad
        single=all(physical_hold_state(k,False) is False for k in PHYSICAL_KEYS if k!=key)
        session.log.append(f"INPUT {key}: keysym={e.keysym!r}, keycode={getattr(e, 'keycode', None)}, "
                           f"focus={focus}, held={physical_hold_state(key,False)}, single={single}, "
                           f"verified={self.real_verified.get()}, mode={session.mode}, "
                           f"ready={session.ready()}, active={session.active_key}, status={session.status}")

    def keydown(self,e):
        if self.real_mode():
            key=motion_key(e,windows=continuous_supported()).lower()
            if key=="escape":
                self.clear_input(); return "break"
            fresh=key not in self.real_pressed
            self.real_pressed.add(key)
            if hasattr(self,"combined_armed") and self.combined_mode():
                self.combined_keydown(key.upper(),fresh,e.widget)
                if fresh and key in ("q","e"):
                    self.log_spin_key(e,key.upper())
                return "break"
            if self.tray_mode():
                if self.lift_mode():
                    if key in ("up","down") and fresh and e.widget is self.pad and self.real_session.ready():
                        other=("DOWN" if key=="up" else "UP")
                        allowed=(self.real_verified.get() and safe_focus_get(self.root) is self.pad
                                 and physical_hold(key.upper(),False)
                                 and physical_hold_state(other,False) is False
                                 and all(physical_hold_state(k,False) is False for k in PHYSICAL_KEYS if k!=key.upper()))
                        self.real_session.begin(key.upper(),allowed)
                    return "break"
                if key in ("left","right") and fresh and e.widget is self.pad and self.real_session.ready():
                    allowed=(self.real_verified.get() and safe_focus_get(self.root) is self.pad
                             and physical_hold(key.upper(),False)
                             and all(physical_hold_state(k,False) is False for k in PHYSICAL_KEYS if k!=key.upper()))
                    if self.real_session.begin(combined_action(key.upper())[1],allowed):
                        self.real_physical_key=key.upper()
                elif key in ("up","down"):
                    set_changed(self.real_status,"Select Real lift for lift commands")
                return "break"
            if key in ("q","e"):
                if fresh and e.widget is self.pad and self.real_session.ready() and not self.real_session.pending_key():
                    allowed=(self.real_verified.get() and not self.drag
                             and safe_focus_get(self.root) is self.pad
                             and physical_hold(key.upper(),False)
                             and all(physical_hold_state(k,False) is False for k in PHYSICAL_KEYS if k!=key.upper()))
                    if self.real_session.begin(combined_action(key.upper())[1],allowed):
                        self.real_physical_key=key.upper()
                if fresh:
                    self.log_spin_key(e,key.upper())
                return "break"
            if key in ("w","a","s","d") and e.widget is self.pad:
                if fresh:
                    allowed=(self.real_verified.get() and not self.drag
                             and safe_focus_get(self.root) is self.pad
                             and physical_hold(key.upper(),False)
                             and all(physical_hold_state(k,False) is False for k in ("Q","E","LEFT","RIGHT","UP","DOWN")))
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
    def keyup(self,e):
        key=motion_key(e,windows=continuous_supported())
        self.real_pressed.discard(key.lower())
        if self.real_mode():
            if key==self.real_session.pending_key():
                self.real_session.clear_pending()
            if not self.real_mouse and key==(self.real_physical_key or self.real_session.active_key):
                self.release_real_input()
            return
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
        if self.mapping_dialog and self.mapping_dialog.window.winfo_exists():
            self.mapping_dialog.close()
            if self.mapping_dialog.window.winfo_exists():
                return
        if self.real_session.busy:
            self.clear_input()
            messagebox.showwarning("Real bench","Wait for the remote session to end. Use hardware E-stop if needed.",parent=self.root)
            return
        if self.bench_dialog and self.bench_dialog.window.winfo_exists():
            self.bench_dialog.close()
            if self.bench_dialog.window.winfo_exists():
                return
        self.disconnect_ros()
        self.disconnect()
        self.disconnect_nng()
        self.root.destroy()
    def motor_summary(self,now):
        return "\n".join([self.real_session.status,*list(self.real_session.log)])

    def draw_preview(self, record, now, width, height):
        sequence, received, frame = record
        stale = now - received > 3
        self.preview_visible=True
        self.view_snapshot=None
        set_changed(self.map_hint,"Preview only · no waypoints or navigation registration")
        if frame.grid and frame.grid.pixels and frame.grid.raster_ready:
            key=("grid",sequence,width,height,stale,id(self.nng_reader))
            set_changed(self.map_status,("STALE — frozen" if stale else "Live mapper raster") +
                        f" · {frame.grid.width} × {frame.grid.height} · {frame.grid.resolution:.3f} m/px · unregistered")
            if key != self._map_key:
                self._map_key=key
                ppm,_,_=grayscale_ppm(frame.grid.pixels,frame.grid.width,frame.grid.height,min(width,1600),min(height,1200))
                self.preview_image=tk.PhotoImage(master=self.root,data=ppm,format="PPM")
                self.map.delete("all")
                self.map.create_image(width/2,height/2,image=self.preview_image)
            return
        if frame.pose_hint is None:
            set_changed(self.map_status,"Mapper frame has no pose; raster unavailable or unsupported")
            self.map.delete("all")
            return
        set_changed(self.map_status,("STALE — frozen" if stale else "Live mapper") +
                    f" · {len(frame.points)} XY points · " + ("stationary accumulation · " if self.accumulated_preview.get() else "") + "pose/frame provisional")
        key=("nng",sequence,width,height,self.preview_scale,stale,id(self.nng_reader),self.accumulated_preview.get())
        if key==self._map_key:
            return
        self._map_key=key
        c=self.map
        c.delete("all")
        # Use the pose-shaped field as a provisional local display transform.
        # Never combine with ROS global position or route drafts.
        view=Viewport(frame.pose_hint,width,height,self.preview_scale)
        raster_view=Viewport(frame.pose_hint,min(width,1600),min(height,1200),self.preview_scale)
        self.preview_image=tk.PhotoImage(master=self.root,data=preview_ppm(frame.points,raster_view),format="PPM")
        c.create_image(width/2,height/2,image=self.preview_image)
        xmin,xmax,ymin,ymax=view.bounds()
        spacing=.5 if self.preview_scale>=60 else 1.
        for i in range(math.floor(xmin/spacing),math.ceil(xmax/spacing)+1):
            c.create_line(*view.screen(i*spacing,ymin),*view.screen(i*spacing,ymax),fill="#253645")
        for i in range(math.floor(ymin/spacing),math.ceil(ymax/spacing)+1):
            c.create_line(*view.screen(xmin,i*spacing),*view.screen(xmax,i*spacing),fill="#253645")
        # The icon marks the inferred preview origin/heading, not a verified pose.
        self.agv_icon.draw(c,width/2,height/2,view.scale)
        c.create_text(12,12,anchor="nw",fill="#f3b568",
                      text="SLAM PREVIEW  ·  "+str(spacing)+" m grid · 980 × 650 mm body")
        c.create_text(12,height-12,anchor="sw",fill=self.fg,
                      text="Mapper-local XY · provisional robot-up alignment")

    def draw_motion_view(self,now):
        c=self.map
        W,H=max(c.winfo_width(),10),max(c.winfo_height(),10)
        if self.survey is not None:
            self.preview_visible=True
            self.view_snapshot=None
            if now-self.survey_draw_at<.5:
                return
            self.survey_draw_at=now
            snapshot=self.survey.snapshot()
            if self.survey.stop_event.is_set(): self.survey_button.configure(text="Картография")
            set_changed(self.map_hint,"Растр 5 см · чёрный: занято · белый: наблюдалось свободным · серый: неизвестно" if snapshot.get("occupancy") else "Нет растра ICP · предварительные одометрические отражения 10 см")
            set_changed(self.map_status,f"{snapshot['reason']} · ICP принято {snapshot.get('slam_accepted',0)} / отклонено {snapshot.get('slam_rejected',0)} · {len(snapshot.get('occupancy',()))} ячеек · граф {snapshot.get('graph_nodes',0)} / петель {snapshot.get('loop_constraints',0)} · {snapshot['frames']} кадров · {snapshot.get('keyframes',0)} ключевых"+(" (лимит)" if snapshot.get("keyframes_truncated") or snapshot.get("loop_truncated") else ""))
            from live_survey import render
            self.preview_image=tk.PhotoImage(master=self.root,data=render(snapshot,W,H),format="PPM")
            c.delete("all")
            c.create_image(W/2,H/2,image=self.preview_image)
            c.create_text(12,12,anchor="nw",fill="#f3b568",text="КАРТОГРАФИЯ · SLAM PREVIEW · НЕ ДЛЯ НАВИГАЦИИ")
            return
        state=self.map_state
        pose=self.shadow.mapped_pose(now)
        map_id=map_identifier(self.ros_messages,now)
        state.observe(pose,map_id)
        preview=self.nng_reader.preview(self.accumulated_preview.get()) if self.nng_reader is not None and self.preview_enabled.get() else None
        if preview is not None:
            self.draw_preview(preview,now,W,H)
            return
        self.preview_visible=False
        self.preview_image=None
        set_changed(self.map_hint,"Click map to add local draft points · never dispatches a task")
        display_pose=state.pose or (0.,0.,0.)
        view=Viewport(display_pose,W,H,self.map_scale)
        self.view_snapshot=view if state.live else None
        grid=state.grid
        layer=grid if grid is not None and grid.map_id==state.map_id and state.pose is not None else None
        caption=("Localized · "+str(state.map_id)) if state.live else "Localization unavailable — map frozen" if state.pose else "Waiting for localized pose and map ID"
        caption+=" · "+("occupancy layer" if layer else "grid only; no verified SLAM layer")+" · "+str(len(state.waypoints))+" draft points"
        set_changed(self.map_status,caption)
        key=(W,H,display_pose,self.map_scale,state.live,state.pose is not None,state.map_id,id(layer),tuple(state.waypoints),tuple(state.path))
        if key==self._map_key:return
        self._map_key=key; c.delete("all")
        xmin,xmax,ymin,ymax=view.bounds()
        spacing=.5 if self.map_scale>=60 else 1.
        for i in range(math.floor(xmin/spacing), math.ceil(xmax/spacing)+1):
            c.create_line(*view.screen(i*spacing,ymin),*view.screen(i*spacing,ymax),fill="#253645")
        for i in range(math.floor(ymin/spacing),math.ceil(ymax/spacing)+1):
            c.create_line(*view.screen(xmin,i*spacing),*view.screen(xmax,i*spacing),fill="#253645")
        if layer:
            drawn=0
            for poly in layer.runs:
                if max(p[0] for p in poly)<xmin or min(p[0] for p in poly)>xmax or max(p[1] for p in poly)<ymin or min(p[1] for p in poly)>ymax: continue
                if drawn>=2000:
                    c.create_text(W/2,24,text="Dense map — zoom in for complete layer",fill="#f3b568")
                    break
                c.create_polygon(*[v for p in poly for v in view.screen(*p)],fill="#758694",outline="")
                drawn+=1
        for segment in state.segments():
            c.create_line(*[v for p in segment for v in view.screen(*p)],fill="#65d6b1",width=2)
        if len(state.waypoints)>1:
            c.create_line(*[v for p in state.waypoints for v in view.screen(*p)],fill="#f3b568",dash=(4,4),width=2)
        for i,p in enumerate(state.waypoints,1):
            x,y=view.screen(*p)
            c.create_oval(x-10,y-10,x+10,y+10,fill="#f3b568",outline="")
            c.create_text(x,y,text=str(i),fill="#111e29",font=("Segoe UI",9,"bold"))
        self.agv_icon.draw(c,W/2,H/2,view.scale)
        c.create_text(12,12,anchor="nw",fill="#a9bac9",text="ROBOT UP  ·  "+str(spacing)+" m grid · 980 × 650 mm body")
        if state.pose is not None:
            x,y,a=state.pose
            c.create_text(12,H-12,anchor="sw",fill=self.fg,text=f"x {x:.3f} m   y {y:.3f} m   yaw {math.degrees(a):.1f}°")
        else:
            c.create_text(W/2,H-12,text="No map position · schematic centre",fill="#a9bac9")
    
    def tick(self):
        now=time.monotonic()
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
                if self.speed_test_dialog and self.speed_test_dialog.window.winfo_exists():
                    self.speed_test_dialog.stop("Связь прервана")
                if self.survey is not None: self.survey.stop()
                self.ros_messages.clear()
                self.error_history.reset()
                self.equipment_monitor.reset()
                self.shadow.disconnect()
                self.map_state.disconnect()
                self.dashboard.reset()
                self.ros_status.set("ROS 2 disconnected: "+v)
                self.ros_reader=None
                self.real_verified.set(False)
                if self.real_session.busy or self.combined_armed: self.clear_input()
            elif k=="status": self.ros_status.set(v)
            elif k=="sample":
                kind,data,received,sample_time,sequence=v
                self.ros_messages[kind]=(data,received)
                self.equipment_monitor.observe(kind,data,received)
                self.dashboard.observe(kind,data,received)
                if kind=="status":
                    if self.speed_test_dialog and self.speed_test_dialog.window.winfo_exists():
                        self.speed_test_dialog.observe(data,received,sample_time,sequence,time.monotonic())
                    self.error_history.observe(data,received)
                    self.shadow.observe(data,received,sample_time,sequence)
                set_changed(self.ros_status,"ROS 2 connected — shared SSH; see sample age")
        ready,done=self.real_session.poll()
        if ready and self.real_mode():
            if safe_focus_get(self.root) is not self.pad:
                self.real_session.clear_pending()
            self.pad.focus_set()
        if done:
            self.drag=False; self.real_mouse=False
            self.real_physical_key=None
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
        self.refresh_bench_speed_controls()
        if self.real_session.busy:
            allowed=(self.real_mode() and self.real_verified.get()
                     and safe_focus_get(self.root) is self.pad)
            if self.real_session.active_key:
                physical_key=self.real_physical_key or self.real_session.active_key
                allowed=allowed and all(physical_hold_state(k,False) is False for k in PHYSICAL_KEYS
                                        if k!=physical_key)
                physical=physical_hold_state(physical_key,self.real_mouse)
                if allowed and physical is False:
                    # Windows may report the release before Tk dispatches KeyRelease.
                    self.release_real_input()
                else:
                    self.real_session.refresh(allowed and physical is True)
            pending=self.real_session.pending_key()
            if pending:
                physical=physical_hold_state(pending,False)
                single=all(physical_hold_state(k,False) is False for k in PHYSICAL_KEYS if k!=pending)
                self.real_session.service_switch(allowed and self.connected_reader() is not None,
                                                 physical is True,single)
            set_changed(self.real_status,self.real_session.status)
        elif done:
            status=self.real_session.status
            if self.combined_mode() and self.combined_armed:
                status+="; verify rest, then SELECT next axis"
            set_changed(self.real_status,status)
        x,y={"W":(0.,1.),"S":(0.,-1.),"A":(-1.,0.),"D":(1.,0.)}.get(self.real_session.active_key,(0.,0.))
        self.motor_state.config(text=spin_intent(self.real_physical_key) or "Manual bench · one active axis")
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
        rv,rw=self.shadow.velocities(now)
        self.value.config(text="v "+display(rv," m/s")+"    ω "+display(rw," rad/s"))
        connected=self.ros_reader is not None or self.client is not None or self.nng_reader is not None
        connect_text="Disconnect" if connected else "Connect"
        if self.connect_button.cget("text")!=connect_text: self.connect_button.config(text=connect_text)
        connection_text="ROS: "+self.ros_status.get()+"  |  MQTT: "+self.status.get()
        if self.connection_label.cget("text")!=connection_text: self.connection_label.config(text=connection_text)
        if now-self.last_visual>=.1:
            self.last_visual=now
            self.draw_motion_view(now)
        if now-self.last_render>=.5:
            self.last_render=now
            mode,source=self.current_work_mode()
            color={"MANUAL":"#f3b568","AUTOMATIC":self.accent,"CONFLICT":"#f18b8b"}.get(mode,"#adb9c7")
            if self.work_mode_label.cget("text")!=WORK_MODE_LABELS[mode]:
                self.work_mode_label.config(text=WORK_MODE_LABELS[mode],fg=color)
            if self.work_mode_source.cget("text")!=source:
                self.work_mode_source.config(text=source)
            if self.work_mode_dialog and self.work_mode_dialog.window.winfo_exists():
                self.work_mode_dialog.update()
            set_changed(self.nng_status,self.nng_summary(now))
            self.dashboard.draw(self.telemetry_canvas,now)
            rec=self.ros_messages.get("status")
            data=rec[0] if rec and 0<=now-rec[1]<=2 else {}
            self.health_label.config(text="Mode: "+display(data.get("mode"))+"   Fault: "+display(data.get("error_code"))+"\nRaw: "+code_text(data.get("raw_error_code"))+"\nMotors: "+display(data.get("motor_enabled"))+"   E-stop: "+display(data.get("emergency_on"))+"\nReported data only · not safety status")
            if self.error_dialog and self.error_dialog.window.winfo_exists():
                self.error_dialog.update(now)
            if self.diagnostics and self.diagnostics.winfo_exists():
                reader = self.last_nng_reader
                self.replace_text(self.nng_text,json.dumps(reader.status(now),indent=2) +
                                  "\n\nXY preview decoded; pose semantics and map registration remain unverified."
                                  if reader else "No NNG mapping session.")
                self.replace_text(self.motor_text,self.motor_summary(now))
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
        print("Offline checks passed.")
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
