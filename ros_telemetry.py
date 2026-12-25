"""Desktop SSH reader and diagnostic formatting. No ROS or MQTT command publishing."""
import json
import math
import re
import shlex
import threading
import time
from pathlib import Path

from ros_telemetry_bridge import PREFIX, TOPICS

DEFAULT_NS = "/nsid_9c_04_b6_38_05_87"
STALE_SECONDS = {"status": 5, "base_control_status": 5, "battery": 15,
                 "localizer_pose": 5, "localizer_pose_ext": 5, "app_running_status": 10,
                 "KeyPartStatus": 20, "keypart": 20, "camera": 20, "planningStatus": 5}
MAX_LINE = 512_000


def remote_command(namespace):
    source = Path(__file__).with_name("ros_telemetry_bridge.py").read_text(encoding="utf-8")
    return _remote_python(namespace, source)


def _remote_python(namespace, source, args=()):
    if not re.fullmatch(r"/[A-Za-z0-9_]+(?:/[A-Za-z0-9_]+)*", namespace):
        raise ValueError("Invalid ROS namespace")
    setup = (
        "source /opt/ros/foxy/setup.bash && "
        "export ROS_DOMAIN_ID=42 && "
        "export NAV_PREFIX=/catkin_ws/install/nav_interfaces && "
        'export AMENT_PREFIX_PATH="$NAV_PREFIX:${AMENT_PREFIX_PATH:-}" && '
        'export PYTHONPATH="$NAV_PREFIX/lib/python3.8/site-packages:/catkin_ws/host/usr/lib/python/dist-packages:${PYTHONPATH:-}" && '
        # KUKA bind-mounts the host ARM64 libraries under these paths.
        # Keep the native ROS paths first; libpython3.8 is on the host mount.
        'export LD_LIBRARY_PATH="$NAV_PREFIX/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}'
        ':/catkin_ws/host/usr/lib/linux-gnu:/catkin_ws/host/lib/linux-gnu'
        ':/catkin_ws/host/usr/lib/linux-gnu/blas:/catkin_ws/host/usr/lib/linux-gnu/lapack'
        ':/catkin_ws/host/usr/lib/linux-gnu/openblas-pthread'
        ':/catkin_ws/host/usr/lib/linux-gnu/openblas-serial'
        ':/catkin_ws/host/usr/lib/linux-gnu/openblas-openmp" && '
        "exec python3 -u -c " + shlex.quote(source) + " " + shlex.quote(namespace)
        + "".join(" " + shlex.quote(arg) for arg in args)
    )
    # Use existing permissions only; never prompt for sudo or change sudoers.
    command = "docker exec -i ros2runtime /bin/bash -c " + shlex.quote(setup)
    return (
        "if docker inspect ros2runtime >/dev/null 2>&1; then exec " + command +
        "; elif sudo -n docker inspect ros2runtime >/dev/null 2>&1; then exec sudo -n " + command +
        "; else echo 'Cannot access ros2runtime: check existing Docker permissions' >&2; exit 1; fi"
    )


def parse_line(line):
    if len(line) > MAX_LINE or not line.startswith(PREFIX.encode()):
        return None
    try:
        obj = json.loads(line[len(PREFIX):])
        if not isinstance(obj, dict):
            return None
        if obj.get("type") == "ready" and isinstance(obj.get("namespace"), str):
            return obj
        if obj.get("type") != "sample" or obj.get("topic") not in TOPICS or not isinstance(obj.get("data"), dict):
            return None
        age = obj.get("sample_age")
        if type(age) not in (int, float) or not math.isfinite(age) or age < 0:
            return None
        if "sample_time" in obj or "sequence" in obj:
            ts,seq=obj.get("sample_time"),obj.get("sequence")
            if type(ts) not in (int,float) or not math.isfinite(ts) or ts<0 or type(seq) is not int or seq<1:
                return None
        return obj
    except (ValueError, TypeError, UnicodeError, RecursionError, OverflowError):
        return None


class SSHReader:
    def __init__(self, host, user, password, namespace, offer):
        self.host, self.user, self.namespace = host, user, namespace
        self.password = password
        self.offer = offer
        self.stop = threading.Event()
        self._transport = None
        self._ready = threading.Event()
        self.thread = threading.Thread(target=self.run, daemon=True)

    def start(self):
        self.thread.start()

    def close(self):
        self.stop.set()
        self._ready.clear()

    def is_ready(self):
        transport = self._transport
        return bool(not self.stop.is_set() and self._ready.is_set() and transport is not None
                    and transport.is_active() and transport.is_authenticated())

    def open_control_channel(self):
        # Called from a worker thread, never the Tk event loop.
        transport = self._transport
        if not self.is_ready() or transport is None:
            raise RuntimeError("ROS 2 SSH connection is not ready")
        channel = transport.open_session(timeout=7)
        if not self.is_ready() or self._transport is not transport:
            channel.close()
            raise RuntimeError("ROS 2 SSH connection changed during channel setup")
        return channel

    def run(self):
        client = None
        channel = None
        error_tail = ""
        try:
            import paramiko
            client = paramiko.SSHClient()
            client.load_system_host_keys()
            # Windows OpenSSH writes the host key here. Unknown keys fail closed.
            known_hosts = Path.home() / ".ssh" / "known_hosts"
            if known_hosts.exists():
                client.load_host_keys(str(known_hosts))
            client.set_missing_host_key_policy(paramiko.RejectPolicy())
            client.connect(self.host, username=self.user, password=self.password or None,
                           timeout=7, banner_timeout=7, auth_timeout=10,
                           look_for_keys=True, allow_agent=True)
            self.password = None
            if self.stop.is_set():
                return
            transport = client.get_transport()
            self._transport = transport
            transport.set_keepalive(5)
            channel = transport.open_session(timeout=7)
            channel.settimeout(4)
            channel.exec_command(remote_command(self.namespace))
            self.offer("status", "SSH connected — waiting for ROS 2")
            buffer = b""
            next_ping = 0
            started = time.monotonic()
            ready = False
            while not self.stop.is_set():
                now = time.monotonic()
                if now >= next_ping:
                    channel.sendall(b"ping\n")
                    next_ping = now + 2
                if channel.recv_stderr_ready():
                    error_tail = (error_tail + channel.recv_stderr(8192).decode("utf-8", "replace"))[-1600:]
                if channel.recv_ready():
                    buffer += channel.recv(32768)
                    while b"\n" in buffer:
                        line, buffer = buffer.split(b"\n", 1)
                        obj = parse_line(line)
                        if obj is None:
                            continue
                        if obj["type"] == "ready":
                            if obj["namespace"] != self.namespace:
                                raise RuntimeError("Unexpected ROS namespace")
                            ready = True
                            self.offer("status", "ROS 2 reader connected — waiting for samples")
                        elif ready:
                            if obj["topic"] == "status": self._ready.set()
                            self.offer("sample", (obj["topic"], obj["data"], time.monotonic() - obj["sample_age"], obj.get("sample_time"),obj.get("sequence")))
                    if len(buffer) > MAX_LINE:
                        raise RuntimeError("Oversized ROS telemetry line")
                if channel.exit_status_ready() and not channel.recv_ready():
                    raise RuntimeError("ROS reader exited: " + (error_tail.strip() or str(channel.recv_exit_status())))
                if not ready and now - started > 25:
                    raise RuntimeError("No ROS bridge handshake: " + error_tail.strip())
                self.stop.wait(.04)
        except Exception as exc:
            if not self.stop.is_set():
                self.offer("ended", str(exc))
        finally:
            self._ready.clear()
            self._transport = None
            self.password = None
            if channel is not None:
                channel.close()
            if client is not None:
                client.close()


def summary(records, now, display):
    lines = []
    fields = {
        "status": [
            ("Mode (raw)", "mode", ""), ("Ready", "amr_ready", ""),
            ("Ready to move", "amr_readytomove", ""), ("Motors enabled", "motor_enabled", ""),
            ("Emergency", "emergency_on", ""), ("Obstacle", "obstaclestate_on", ""),
            ("Safety PLC (raw)", "safety_plc_state", ""), ("Localized", "localizer_normal", ""),
            ("X (reported)", "agv_x", " m"), ("Y (reported)", "agv_y", " m"),
            ("Heading", "agv_h", " rad"), ("Linear velocity", "fused_v", " m/s"),
            ("Angular velocity", "fused_w", " rad/s"), ("Error code", "error_code", ""),
        ],
        "base_control_status": [
            ("Error code", "error_code", ""), ("Time sync fault", "timesync_fault", ""),
            ("Controller offline", "controller_offline", ""), ("Odometry timeout", "odom_timeout", ""),
        ],
        "planningStatus": [(k, k, "") for k in ("task_id", "task_status", "safe_status", "error_code", "remote_control_status")],
        "battery": [],
        "localizer_pose": [("Map ID", "map_id", ""), ("Quality", "kuka_localizer_pose_quality", ""),
                           ("FPS (reported)", "fps", "")],
        "localizer_pose_ext": [("Map match (raw)", "map_match_rate", ""),
                               ("Confidence (raw)", "pose_confidence", ""),
                               ("Source (raw)", "pose_source", "")],
        "app_running_status": [("Device number", "device_number", ""), ("Current map", "current_map", ""),
                               ("Navigation mode (raw)", "navigation_mode", ""),
                               ("Master mode (raw)", "master_mode", ""),
                               ("Software", "software_version", ""), ("Connection (raw)", "connection_status", "")],
    }
    for kind in TOPICS:
        record = records.get(kind)
        if record is None:
            lines.append(kind + ": waiting for data")
            continue
        data, received = record
        age = max(0, now - received)
        marker = "STALE" if age > STALE_SECONDS[kind] else "recent"
        lines.append(f"{kind}: {marker} · sample received {age:.1f}s ago")
        if kind == "status" and data.get("localizer_normal") is not True:
            lines.append("  Position not localized — do not use for navigation.")
        for label, key, unit in fields.get(kind, []):
            lines.append(f"  {label}: {display(data.get(key), unit)}")
        if kind in ("KeyPartStatus", "keypart", "camera"):
            lines.append("  Latest report only; see equipment status for per-device data.")
        if kind == "battery":
            # Keep vendor field names until the exact firmware schema is verified.
            for key, value in data.items():
                if value is None or isinstance(value, (str, bool, int, float)):
                    lines.append(f"  {key}: {display(value)}")
        if kind == "localizer_pose" and isinstance(data.get("pose"), dict):
            for key in ("x", "y", "theta"):
                lines.append(f"  pose.{key}: {display(data['pose'].get(key))}")
        lines.append("")
    return "\n".join(lines)
