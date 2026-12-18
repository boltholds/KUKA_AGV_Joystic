"""Explicit, separate bench-pulse dialog. Joystick input never reaches this transport."""
import queue
import threading
import time
from pathlib import Path
import tkinter as tk
from tkinter import ttk, simpledialog, messagebox
from ros_telemetry import _remote_python
from bench_pulse import DIRECTIONS, CONFIRM_SECONDS


def command(namespace, direction):
    if direction not in DIRECTIONS:
        raise ValueError('invalid direction')
    source = Path(__file__).with_name('bench_pulse.py').read_text(encoding='utf-8')
    return _remote_python(namespace, source, (direction,))


def worker(host, user, password, namespace, direction, events, go, cancel):
    client = channel = None
    try:
        import paramiko
        client = paramiko.SSHClient()
        client.load_system_host_keys()
        known = Path.home()/'.ssh'/'known_hosts'
        if known.exists():
            client.load_host_keys(str(known))
        client.set_missing_host_key_policy(paramiko.RejectPolicy())
        client.connect(host, username=user, password=password or None,
                       timeout=7, banner_timeout=7, auth_timeout=10,
                       look_for_keys=True, allow_agent=True)
        if cancel.is_set():
            return
        channel = client.get_transport().open_session(timeout=7)
        channel.settimeout(2)
        channel.exec_command(command(namespace, direction))
        deadline = time.monotonic()+50
        buf = b''
        ready = sent = False
        ready_until = 0.
        while time.monotonic() < deadline:
            if cancel.is_set() and not sent:
                return
            if channel.recv_ready():
                chunk = channel.recv(8192)
                if not chunk:
                    break
                buf += chunk
                while b'\n' in buf:
                    line, buf = buf.split(b'\n', 1)
                    line = line.decode('utf-8', 'replace')
                    events.put(('log', line))
                    if line.startswith('READY:') and not ready:
                        ready = True
                        ready_until = time.monotonic()+CONFIRM_SECONDS-2
                        events.put(('ready', ready_until))
                if len(buf)>65536:
                    raise RuntimeError('oversized response')
            if channel.recv_stderr_ready():
                events.put(('log', channel.recv_stderr(8192).decode('utf-8','replace')))
            if channel.exit_status_ready() and not channel.recv_ready():
                events.put(('log', 'Remote exit: '+str(channel.recv_exit_status())))
                return
            if ready and go.is_set() and not sent and not cancel.is_set():
                if time.monotonic() >= ready_until:
                    events.put(('log', 'Local confirmation window expired; GO not sent.'))
                    return
                sent = True  # Never retry after an ambiguous send.
                channel.sendall(b'GO\n')
                events.put(('log', 'GO sent over SSH; waiting for robot result.'))
            time.sleep(.02)
        if not cancel.is_set():
            events.put(('log', 'Connection ended or timed out; physical stop not established by this client.'))
    except Exception as exc:
        events.put(('log', 'SSH/ROS error: '+str(exc)))
    finally:
        if channel is not None:
            channel.close()
        if client is not None:
            client.close()
        events.put(('done', None))


class BenchDialog:
    def __init__(self, parent, host, user, namespace):
        self.window = tk.Toplevel(parent)
        self.window.title('KUKA — restrained bench only')
        self.window.transient(parent)
        self.window.geometry('760x460')
        self.host, self.user, self.namespace = host, user, namespace
        self.events = queue.Queue()
        self.go, self.cancel = threading.Event(), threading.Event()
        self.busy = False
        self.ready_until = 0.
        self.prompt = tk.StringVar(value="Not prepared")
        self.direction = tk.StringVar(value='forward')
        self.verified = tk.BooleanVar(value=False)
        ttk.Label(self.window, text=f'{user}@{host}   {namespace}').pack(pady=5)
        ttk.Label(self.window, text='Single 100 ms pulse only. No WASD, no continuous drive. Physical E-stop required.').pack(pady=5)
        ttk.Checkbutton(self.window, variable=self.verified, text='Robot restrained; wheels clear; approved guards, manual operation and E-stop verified').pack(pady=5)
        self.selector = ttk.Combobox(self.window, textvariable=self.direction, values=list(DIRECTIONS), state='readonly')
        self.selector.pack(pady=4)
        self.prepare = ttk.Button(self.window, text='Prepare / check robot', command=self.start)
        self.prepare.pack(pady=4)
        self.fire = ttk.Button(self.window, text='Send ONE pulse', state='disabled', command=self.confirm)
        self.fire.pack(pady=4)
        ttk.Label(self.window, textvariable=self.prompt).pack(pady=3)
        self.log = tk.Text(self.window, height=10, wrap='word')
        self.log.pack(fill='both', expand=True, padx=8, pady=8)
        self.window.protocol('WM_DELETE_WINDOW', self.close)
        self.window.after(30, self.poll)

    def start(self):
        if self.busy or not self.verified.get():
            return
        password = simpledialog.askstring('Bench SSH', 'SSH password (blank for key/agent):', show='*', parent=self.window)
        if password is None:
            return
        self.busy = True
        self.ready_until = 0.
        self.prompt.set("Checking robot — no motion sent")
        self.prepare.configure(state='disabled')
        self.selector.configure(state='disabled')
        self.go.clear(); self.cancel.clear()
        self.log.insert('end', '\nPreparing — no motion sent.\n')
        threading.Thread(target=worker, args=(self.host,self.user,password,self.namespace,self.direction.get(),self.events,self.go,self.cancel), daemon=True).start()

    def confirm(self):
        if self.busy and self.verified.get() and not self.go.is_set() and time.monotonic() < self.ready_until:
            self.fire.configure(state='disabled')
            self.prompt.set("Confirmation sent — verify physical rest")
            self.go.set()

    def poll(self):
        while True:
            try:
                kind, value = self.events.get_nowait()
            except queue.Empty:
                break
            if kind == 'ready' and self.busy and not self.cancel.is_set():
                self.ready_until = value
            elif kind == 'log':
                self.log.insert('end', value+'\n'); self.log.see('end')
            elif kind == 'done':
                self.busy = False
                self.ready_until = 0.
                self.prompt.set('Session ended — read log; verify physical rest')
                self.fire.configure(state='disabled')
                self.prepare.configure(state='normal')
                self.selector.configure(state='readonly')
                self.verified.set(False)
        if self.busy and self.ready_until and not self.go.is_set():
            remaining = self.ready_until-time.monotonic()
            if remaining > 0:
                self.prompt.set('READY — confirm one pulse ({} s)'.format(int(remaining)+1))
                self.fire.configure(state='normal' if self.verified.get() else 'disabled')
            else:
                self.prompt.set('Confirmation expired — prepare again after session ends')
                self.fire.configure(state='disabled')
        self.window.after(30, self.poll)

    def close(self):
        if self.busy and self.go.is_set():
            messagebox.showwarning('Bench pulse', 'Wait for remote result. Use physical E-stop if needed.', parent=self.window)
            return
        self.cancel.set()
        self.window.destroy()
