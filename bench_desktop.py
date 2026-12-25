"""Explicit, separate restrained bench dialog with one-shot and bounded held modes."""
import queue
import threading
import time
from pathlib import Path
import tkinter as tk
from tkinter import ttk, messagebox
from ros_telemetry import _remote_python
from focus_guard import safe_focus_get
from bench_pulse import MODES, STREAM_MODES, KEY_DIRECTIONS, TRAY_KEYS, LIFT_KEYS, CONFIRM_SECONDS, BENCH_SPEEDS, validate_bench_speeds


def command(namespace, direction, speeds=BENCH_SPEEDS):
    speeds = validate_bench_speeds(speeds)
    if direction not in MODES:
        raise ValueError('invalid direction')
    source = Path(__file__).with_name('bench_pulse.py').read_text(encoding='utf-8')
    if direction not in ('continuous', 'combined_chassis') and speeds != BENCH_SPEEDS:
        raise ValueError('Custom speeds require main chassis control')
    args = (direction,) if speeds == BENCH_SPEEDS else (direction, *map(str, speeds))
    return _remote_python(namespace, source, args)


def worker(reader, direction, events, go, cancel, intent, held, speeds=BENCH_SPEEDS):
    channel = None
    try:
        if cancel.is_set():
            return
        channel = reader.open_control_channel()
        namespace = reader.namespace
        channel.settimeout(2)
        channel.exec_command(command(namespace, direction, speeds))
        deadline = time.monotonic()+50
        buf = b''
        ready = sent = False
        ready_until = 0.
        while time.monotonic() < deadline:
            if cancel.is_set():
                held.stop()
                if not sent: return
            if not reader.is_ready():
                held.stop()
                if not sent: return
            if channel.recv_ready():
                chunk = channel.recv(8192)
                if not chunk:
                    break
                buf += chunk
                while b'\n' in buf:
                    line, buf = buf.split(b'\n', 1)
                    line = line.decode('utf-8', 'replace')
                    if direction in STREAM_MODES+('tray_hold',) and line.startswith('NEXT ') and sent:
                        seq = line[5:]
                        active = held.current()
                        if not seq.isdigit() or len(seq)>12 or active is None:
                            channel.sendall(b'RELEASE\n' if direction in ('continuous','combined_chassis','tray_hold') and seq.isdigit() and len(seq)<=12 and held.was_released() else b'STOP\n')
                        else:
                            channel.sendall(('HOLD '+seq+' '+(active if direction=='tray_hold' else KEY_DIRECTIONS[active])+'\n').encode('ascii'))
                            if direction in ('continuous','combined_chassis'):
                                # Only an active hold response extends the desktop deadline.
                                # Robot-side lease remains much shorter and independent.
                                deadline = time.monotonic()+10
                        continue
                    events.put(('log', line))
                    if line.startswith('READY:') and not ready:
                        ready = True
                        ready_until = time.monotonic()+CONFIRM_SECONDS-2
                        events.put(('ready', ready_until))
                if len(buf)>65536:
                    raise RuntimeError('oversized response')
            if channel.recv_stderr_ready():
                events.put(('log', channel.recv_stderr(8192).decode('utf-8','replace')))
            if channel.exit_status_ready() and not channel.recv_ready() and not channel.recv_stderr_ready():
                if buf:
                    events.put(('log',buf.decode('utf-8','replace')))
                    buf=b''
                events.put(('log', 'Remote exit: '+str(channel.recv_exit_status())))
                return
            if ready and go.is_set() and not sent and not cancel.is_set():
                if time.monotonic() >= ready_until:
                    events.put(('log', 'Local confirmation window expired; GO not sent.'))
                    return
                sent = True  # Never retry after an ambiguous send.
                token = intent.get_nowait()
                if direction in STREAM_MODES+('tray_pulse','tray_hold','lift_cycle') and held.current() != token.removeprefix('GO '):
                    events.put(('log', 'Input released before GO; no command sent.'))
                    return
                channel.sendall((token+'\n').encode('ascii'))
                if direction in ('continuous','combined_chassis'):
                    deadline = time.monotonic()+10
                events.put(('log', token+' sent over SSH; waiting for robot result.'))
            time.sleep(.005 if direction=='tray_hold' else .02)
        if not cancel.is_set():
            if time.monotonic() >= deadline:
                reason = ("Control response watchdog expired" if sent and direction in ('continuous','combined_chassis')
                          else "Preparation response timeout" if not sent else "Bounded test response timeout")
            else:
                reason = "Control connection ended without a final result"
            events.put(('log', 'CONTROL_ERROR: '+reason+'; physical stop not established by this client.'))
    except Exception as exc:
        events.put(('log', 'SSH/ROS error: '+str(exc)))
    finally:
        if channel is not None:
            channel.close()
        events.put(('done', None))


def pad_key(x, y, center=100, radius=85, deadzone=25):
    dx, dy = x-center, y-center
    if dx*dx+dy*dy <= deadzone*deadzone or dx*dx+dy*dy > radius*radius:
        return None
    if abs(dx)>abs(dy):
        return 'D' if dx>0 else 'A'
    return 'S' if dy>0 else 'W'


class HeldInput:
    """Thread-safe latest input; freshness originates in the GUI event loop."""
    def __init__(self):
        self.lock=threading.Lock()
        self.key=None
        self.at=0.
        self.released=False

    def begin(self, key):
        if key not in KEY_DIRECTIONS and key not in TRAY_KEYS and key not in LIFT_KEYS:
            raise ValueError('invalid held direction')
        with self.lock:
            self.key=key
            self.released=False
            self.at=time.monotonic()

    def refresh(self):
        with self.lock:
            if self.key is not None:
                now=time.monotonic()
                if now-self.at > .15:
                    self.key=None  # UI stall must not resurrect the old hold.
                else:
                    self.at=now

    def stop(self):
        with self.lock:
            self.key=None
            self.released=False

    def release(self):
        with self.lock:
            # A stale input cannot be promoted into an ordinary release.
            self.released=bool(self.key and time.monotonic()-self.at <= .15)
            self.key=None
            return self.released

    def was_released(self):
        with self.lock:
            return self.released

    def current(self):
        with self.lock:
            return self.key if self.key and time.monotonic()-self.at <= .15 else None


class KeyboardGate:
    """One fresh key chord per prepared session; repeated keys never dispatch."""
    def __init__(self):
        self.pressed = set()
        self.ready = False
        self.space_armed = False
        self.used = False

    def prepare(self):
        self.ready = True
        self.space_armed = False
        self.used = False

    def invalidate(self):
        self.ready = False
        self.space_armed = False

    def press(self, key):
        key = key.lower()
        if key in self.pressed:
            return None
        self.pressed.add(key)
        if not self.ready or self.used:
            return None
        if key == 'space':
            self.space_armed = not any(k.upper() in KEY_DIRECTIONS for k in self.pressed)
        elif key.upper() in KEY_DIRECTIONS and self.space_armed and 'space' in self.pressed:
            self.used = True
            return 'GO '+key.upper()
        return None

    def release(self, key):
        self.pressed.discard(key.lower())
        if key.lower() == 'space':
            self.space_armed = False


class BenchDialog:
    def __init__(self, parent, reader):
        self.window = tk.Toplevel(parent)
        self.window.title('KUKA — restrained bench only')
        self.window.transient(parent)
        self.window.geometry('760x760')
        self.reader=reader
        host,user,namespace=reader.host,reader.user,reader.namespace
        self.events = queue.Queue()
        self.go, self.cancel = threading.Event(), threading.Event()
        self.intent = queue.Queue(maxsize=1)
        self.keyboard = KeyboardGate()
        self.held = HeldInput()
        self.held_key = None
        self.mouse_down = False
        self.held_mouse = False
        self.session_mode = None
        self.busy = False
        self.ready_until = 0.
        self.prompt = tk.StringVar(value="Not prepared")
        self.direction = tk.StringVar(value='held')
        self.verified = tk.BooleanVar(value=False)
        ttk.Label(self.window, text=f'{user}@{host}   {namespace}').pack(pady=5)
        ttk.Label(self.window, text='Held mode: one bounded 1 s stream per preparation. Physical E-stop required.').pack(pady=5)
        ttk.Checkbutton(self.window, variable=self.verified, text='Robot restrained; wheels clear; approved guards, manual operation and E-stop verified').pack(pady=5)
        self.selector = ttk.Combobox(self.window, textvariable=self.direction, values=[mode for mode in MODES if mode not in ("continuous","combined_chassis","tray_pulse","tray_hold","lift_cycle")], state='readonly')
        self.selector.pack(pady=4)
        self.prepare = ttk.Button(self.window, text='Prepare / check robot', command=self.start)
        self.prepare.pack(pady=4)
        self.fire = ttk.Button(self.window, text='Send ONE pulse', state='disabled', command=self.confirm)
        self.fire.pack(pady=4)
        ttk.Label(self.window, textvariable=self.prompt).pack(pady=3)
        self.keypad = ttk.Label(self.window, text='Held: press WASD or hold/drag pad — no SPACE required', takefocus=True, relief='groove', padding=10)
        self.keypad.pack(pady=4)
        self.pad = tk.Canvas(self.window,width=200,height=200,bg='#132330',highlightthickness=1,takefocus=True)
        self.pad.pack(pady=4)
        self.draw_pad()
        self.pad.bind('<ButtonPress-1>', self.pad_press)
        self.pad.bind('<B1-Motion>', self.pad_move)
        self.pad.bind('<ButtonRelease-1>', self.pad_release)
        self.pad.bind('<Leave>', self.pad_release)
        self.window.bind('<KeyPress>', self.keypress)
        self.window.bind('<KeyRelease>', self.keyrelease)
        self.window.bind('<FocusOut>', lambda e: self.window.after_idle(self.focus_check))
        self.log = tk.Text(self.window, height=10, wrap='word')
        self.log.pack(fill='both', expand=True, padx=8, pady=8)
        self.window.protocol('WM_DELETE_WINDOW', self.close)
        self.window.after(30, self.poll)

    def start(self):
        if self.busy or not self.verified.get():
            return
        if not self.reader.is_ready():
            self.prompt.set('Connect ROS 2 first; no additional SSH login')
            return
        self.busy = True
        self.ready_until = 0.
        self.prompt.set("Checking robot — no motion sent")
        self.prepare.configure(state='disabled')
        self.selector.configure(state='disabled')
        self.go.clear(); self.cancel.clear()
        self.intent = queue.Queue(maxsize=1)
        self.keyboard.invalidate()
        self.held.stop(); self.held_key=None; self.mouse_down=False; self.held_mouse=False
        self.draw_pad()
        self.session_mode = self.direction.get()
        self.log.insert('end', '\nPreparing — no motion sent.\n')
        threading.Thread(target=worker, args=(self.reader,self.session_mode,self.events,self.go,self.cancel,self.intent,self.held), daemon=True).start()

    def draw_pad(self, key=None):
        self.pad.delete('all')
        self.pad.create_oval(15,15,185,185,outline='#557084',width=2)
        self.pad.create_oval(75,75,125,125,outline='#557084')
        self.pad.create_line(20,100,180,100,fill='#40566b')
        self.pad.create_line(100,20,100,180,fill='#40566b')
        positions={'W':(100,38),'S':(100,162),'A':(38,100),'D':(162,100)}
        for k,(x,y) in positions.items():
            self.pad.create_text(x,y,text=k,fill='#93e7ca' if k==key else '#ffffff',font=('Arial',14,'bold'))
        x,y=positions.get(key,(100,100))
        self.pad.create_oval(x-12,y-12,x+12,y+12,fill='#65d6b1',outline='')

    def can_hold(self):
        return (self.session_mode == 'held' and self.busy and self.verified.get()
                and not self.cancel.is_set() and not self.go.is_set()
                and time.monotonic() < self.ready_until)

    def begin_hold(self,key,mouse=False):
        if not self.can_hold() or key not in KEY_DIRECTIONS:
            return
        self.held.begin(key)
        self.held_key=key
        self.held_mouse=mouse
        self.draw_pad(key)
        self.confirm('GO '+key)

    def end_hold(self):
        self.held.stop(); self.held_key=None; self.held_mouse=False
        self.draw_pad()

    def pad_press(self,event):
        if not self.can_hold():
            return 'break'
        self.pad.focus_set()
        self.mouse_down=True
        self.pad_move(event)
        return 'break'

    def pad_move(self,event):
        if not self.mouse_down:
            return 'break'
        key=pad_key(event.x,event.y)
        if self.held_mouse:
            if key != self.held_key:
                self.end_hold(); self.mouse_down=False
        elif key:
            self.begin_hold(key,mouse=True)
        return 'break'

    def pad_release(self,event=None):
        self.mouse_down=False
        if self.held_mouse:
            self.end_hold()
        return 'break'

    def keypress(self, event):
        key = event.keysym.lower()
        if key == 'escape' and self.busy:
            self.end_hold()
            self.mouse_down=False
            if self.go.is_set():
                return 'break'
            self.cancel.set()
            self.keyboard.invalidate()
            self.ready_until = 0.
            return 'break'
        fresh = key not in self.keyboard.pressed
        token = self.keyboard.press(key)
        if self.session_mode == 'held' and key.upper() in KEY_DIRECTIONS and event.widget in (self.keypad,self.pad):
            if fresh and self.can_hold():
                self.begin_hold(key.upper())
            elif fresh and self.held_key and key.upper()!=self.held_key:
                self.end_hold()
            return 'break'
        if token and self.session_mode == 'keyboard' and event.widget == self.keypad:
            self.confirm(token)
        if event.widget == self.keypad and (key == 'space' or key.upper() in KEY_DIRECTIONS):
            return 'break'

    def keyrelease(self, event):
        self.keyboard.release(event.keysym)
        if self.session_mode=='held' and not self.held_mouse and event.keysym.upper()==self.held_key:
            self.end_hold()

    def focus_check(self):
        if self.busy and self.ready_until and self.session_mode in ('keyboard','held'):
            focus = safe_focus_get(self.window)
            if focus not in (self.keypad,self.pad):
                self.end_hold(); self.mouse_down=False
                if self.go.is_set():
                    return
                self.keyboard.invalidate()
                self.cancel.set()
                self.ready_until = 0.
                self.prompt.set('Keyboard focus lost — prepare again')

    def confirm(self, token='GO'):
        if (self.session_mode in ('keyboard','held')) != (token.startswith('GO ')):
            return
        if self.busy and self.verified.get() and not self.go.is_set() and time.monotonic() < self.ready_until:
            self.fire.configure(state='disabled')
            self.prompt.set('Held request sent — release to request stop' if self.session_mode=='held' else 'Confirmation sent — verify physical rest')
            self.intent.put_nowait(token)
            self.go.set()

    def poll(self):
        while True:
            try:
                kind, value = self.events.get_nowait()
            except queue.Empty:
                break
            if kind == 'ready' and self.busy and not self.cancel.is_set():
                self.ready_until = value
                if self.session_mode in ('keyboard','held'):
                    self.keypad.focus_set()
                    self.keyboard.prepare()
            elif kind == 'log':
                self.log.insert('end', value+'\n'); self.log.see('end')
            elif kind == 'done':
                self.busy = False
                self.keyboard.invalidate()
                self.end_hold(); self.mouse_down=False
                self.ready_until = 0.
                self.prompt.set('Session ended — read log; verify physical rest')
                self.fire.configure(state='disabled')
                self.prepare.configure(state='normal')
                self.selector.configure(state='readonly')
                self.verified.set(False)
        if self.busy and self.ready_until and not self.go.is_set():
            remaining = self.ready_until-time.monotonic()
            if remaining > 0:
                hint = 'hold WASD or pad (max 1 s)' if self.session_mode == 'held' else 'SPACE + WASD once' if self.session_mode == 'keyboard' else 'confirm one pulse'
                self.prompt.set('READY — {} ({} s)'.format(hint, int(remaining)+1))
                self.fire.configure(state='normal' if self.verified.get() and self.session_mode not in ('keyboard','held') else 'disabled')
            else:
                self.prompt.set('Confirmation expired — prepare again after session ends')
                self.fire.configure(state='disabled')
        if self.session_mode=='held' and self.go.is_set() and self.held_key:
            if self.verified.get() and safe_focus_get(self.window) in (self.keypad,self.pad):
                self.held.refresh()
            else:
                self.end_hold()
        self.window.after(30, self.poll)

    def close(self):
        if self.busy and self.go.is_set():
            self.end_hold()
            messagebox.showwarning('Bench pulse', 'Wait for remote result. Use physical E-stop if needed.', parent=self.window)
            return
        self.cancel.set()
        self.window.destroy()
