"""Main-pad adapter for the lease-renewed continuous bench transport.

No command leaves simulation mode; only an explicitly prepared session can dispatch.
"""
import collections
import queue
import threading
import time
from bench_desktop import worker, HeldInput
from bench_pulse import KEY_DIRECTIONS, TRAY_KEYS, LIFT_KEYS, BENCH_SPEEDS, validate_bench_speeds

SWITCH_WAIT = 5.0
DEFAULT_BENCH_SPEEDS = (.01, .01)  # start main chassis at minimum, independent of caps
COMBINED_KEYS = tuple(KEY_DIRECTIONS)+tuple(TRAY_KEYS)+tuple(LIFT_KEYS)

def axis_mode(key):
    if key in KEY_DIRECTIONS: return 'combined_chassis'
    if key in TRAY_KEYS: return 'tray_hold'
    if key in LIFT_KEYS: return 'lift_cycle'
    return None

def combined_completed(session):
    """No new axis after an ambiguous or unsuccessful preceding task."""
    if session.busy or session.error is not None or not session.rest_reported or session.exit_code!='0':
        return False
    if session.mode=='combined_chassis':
        return session.rearmable
    return session.mode in ('tray_hold','lift_cycle')



class MainBenchSession:
    def __init__(self):
        self.busy=False
        self.ready_until=0.
        self.held=HeldInput()
        self.events=queue.Queue()
        self.intent=queue.Queue(maxsize=1)
        self.go=threading.Event()
        self.cancel=threading.Event()
        self.log=collections.deque(maxlen=80)
        self.status='Not prepared'
        self.error=None
        self.active_key=None
        self.rearmable=False
        self.normal_release=False
        self.rest_reported=False
        self.release_reported=False
        self.exit_code=None
        self.pending=HeldInput()
        self.pending_until=0.
        self.rearming=False
        self.mode="continuous"
        self._speeds=validate_bench_speeds(DEFAULT_BENCH_SPEEDS)

    @property
    def speeds(self):
        return self._speeds

    def configure_speeds(self, v, w):
        if self.busy:
            raise RuntimeError("Bench profile locked during remote session")
        self._speeds=validate_bench_speeds((v,w))

    def start(self,reader, *, rearm=False, mode="continuous"):
        if mode not in ("continuous","combined_chassis","tray_pulse","tray_hold","lift_cycle") or (rearm and mode!="continuous"):
            return False
        if self.busy or (rearm and not self.rearmable) or reader is None or not reader.is_ready():
            return False
        self.mode=mode
        self.busy=True
        self.ready_until=0.
        self.held.stop(); self.active_key=None
        self.events=queue.Queue(); self.intent=queue.Queue(maxsize=1)
        self.go=threading.Event(); self.cancel=threading.Event()
        self.rearming=rearm
        if not rearm:
            self.clear_pending()
            self.log.clear()
        else:
            self.log.append('--- Fresh preflight for next input ---')
        self.error=None
        self.rearmable=False
        self.normal_release=False
        self.rest_reported=False
        self.release_reported=False
        self.exit_code=None
        self.status='Preparing — no motion sent'
        threading.Thread(target=worker,args=(reader,mode,self.events,self.go,self.cancel,self.intent,self.held,self._speeds if mode in ("continuous","combined_chassis") else BENCH_SPEEDS),daemon=True).start()
        return True

    def ready(self):
        return self.busy and not self.go.is_set() and not self.cancel.is_set() and time.monotonic()<self.ready_until

    def begin(self,key,allowed):
        if not allowed or key not in (TRAY_KEYS if self.mode in ("tray_pulse","tray_hold") else LIFT_KEYS if self.mode=="lift_cycle" else KEY_DIRECTIONS) or not self.ready():
            return False
        self.clear_pending()
        self.rearming=False
        self.held.begin(key)
        self.active_key=key
        self.intent.put_nowait('GO '+key)
        self.go.set()
        self.status=('One full lift cycle requested — release does NOT cancel' if self.mode=='lift_cycle' else 'Tray hold test — release to cease requests' if self.mode=='tray_hold' else 'One tray jog requested — verify rest' if self.mode=='tray_pulse' else 'Held command submitted — release to request zero')
        return True

    def stop(self,reason=None):
        self.clear_pending()
        self.rearming=False
        self.normal_release=False
        self.rearmable=False
        self.held.stop(); self.active_key=None
        if self.busy:
            if not self.go.is_set():
                self.cancel.set()
                self.ready_until=0.
                self.status=reason or 'Preparation cancelled'
            else:
                self.status=('LIFT: software input cleared; task may continue — verify locally' if self.mode=='lift_cycle' else reason or 'Stop requested — wait for robot feedback')

    def release(self):
        if self.active_key and self.go.is_set() and self.held.release():
            self.active_key=None
            self.normal_release=True
            self.status=('Lift task may continue — release does not cancel' if self.mode=='lift_cycle' else 'Stopping — wait for READY, then press new direction')
        elif self.active_key:
            self.stop('Stale input — prepare again')

    def clear_pending(self):
        self.pending.stop()
        self.pending_until=0.

    def pending_key(self):
        if time.monotonic() >= self.pending_until:
            self.clear_pending()
        key=self.pending.current()
        if key is None:
            self.clear_pending()
        return key

    def request_switch(self,key,allowed):
        """A fresh deliberate key-down only; never queue after an abort."""
        if self.mode!="continuous" or not allowed or key not in KEY_DIRECTIONS or not self.busy or self.cancel.is_set():
            return False
        if self.active_key:
            if key == self.active_key:
                return False
            self.release()
        if not (self.normal_release or self.rearming):
            return False
        self.pending.begin(key)
        self.pending_until=time.monotonic()+SWITCH_WAIT
        self.status='Switch requested — keep '+key+' held while stopping'
        return True

    def service_switch(self,allowed,held,only_key):
        """Renew pending operator intent only in the live UI loop."""
        key=self.pending_key()
        if not key:
            return False
        if not allowed or not held:
            self.clear_pending()
            return False
        self.pending.refresh()
        if self.pending_key()!=key:
            return False
        if self.rearming and self.ready() and only_key:
            return self.begin(key,True)
        self.status='Switch to '+key+' pending — keep key held'
        return False

    def refresh(self,allowed):
        if self.active_key:
            if allowed and self.held.current() is not None:
                self.held.refresh()
            else:
                self.stop()

    def poll(self):
        ready_event=done_event=False
        while True:
            try: kind,value=self.events.get_nowait()
            except queue.Empty: break
            if kind=='ready' and self.busy and not self.cancel.is_set():
                self.ready_until=value
                ready_event=True
            elif kind=='log':
                self.log.append(str(value))
                for line in str(value).splitlines():
                    if line.startswith('PULSE_ATTEMPTED ') and line.endswith('; operator released'):
                        self.release_reported=True
                    elif line.startswith('REST_REPORTED'):
                        self.rest_reported=True
                    elif line.startswith('Remote exit:'):
                        self.exit_code=line.partition(':')[2].strip()
                    if line.startswith('CONTROL_ERROR:'):
                        self.error=line.partition(':')[2].strip()
                    elif line.startswith(('RuntimeError:', 'ValueError:', 'SSH/ROS error:')) and self.error is None:
                        self.error=line.partition(':')[2].strip()
                if 'Remote exit:' in value or 'REST_REPORTED' in value or 'Error' in value or 'refused' in value:
                    self.status=str(value)
            elif kind=='done':
                self.held.stop(); self.active_key=None
                self.busy=False; self.ready_until=0.
                self.rearmable=bool(self.mode in ('continuous','combined_chassis') and self.normal_release and self.release_reported and self.rest_reported
                                    and self.exit_code=='0' and self.error is None)
                if not self.rearmable:
                    self.clear_pending()
                    self.rearming=False
                last=next((x for x in reversed(self.log) if 'Remote exit:' in x or 'error:' in x.lower() or 'refused' in x.lower() or 'no motion sent' in x.lower()),None)
                self.status=(self.error+' — ' if self.error else (last+' — ' if last else ''))+'Session ended; verify rest'
                done_event=True
        if self.ready():
            self.status=('READY — hold ↑/↓ for one full cycle ({} s)' if self.mode=='lift_cycle' else 'READY — hold Left/Right for a bounded test ({} s)' if self.mode=='tray_hold' else 'READY — hold Left/Right for one tray jog ({} s)' if self.mode=='tray_pulse' else 'READY — hold WASD/QE or drag pad ({} s)').format(int(self.ready_until-time.monotonic())+1)
        elif self.busy and self.ready_until and not self.go.is_set() and not self.cancel.is_set():
            self.stop()
            self.status='Preparation expired — prepare again'
        return ready_event,done_event
