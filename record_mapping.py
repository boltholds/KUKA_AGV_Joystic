"""Record synchronized ROS and NNG diagnostics on the PC; no motion or map writes."""
import argparse
from collections import Counter
from datetime import datetime, timezone
import getpass
import inspect
import json
from pathlib import Path
import tempfile
import time
import zipfile

from connection_settings import load_connection_settings
from mapping_preview import decode_preview
from nng_mapping import MAX_FRAME
from ros_telemetry import _remote_python
import ros_telemetry_bridge as serializer
from mapping_record_bridge import PREFIX, TOPICS

MAX_NNG_BYTES = 128 * 1024 * 1024
MAX_ROS_BYTES = 64 * 1024 * 1024
MAX_LINE = 1024 * 1024


def bridge_source():
    return ("from array import array\nimport math\n" +
            inspect.getsource(serializer.clean) + "\n" +
            inspect.getsource(serializer.message_to_json) + "\n" +
            Path(__file__).with_name("mapping_record_bridge.py").read_text(encoding="utf-8"))


def frame_metadata(raw, seq, wall, mono):
    meta = {"sequence": seq, "pc_wall_ns": wall, "pc_monotonic_ns": mono,
            "bytes": len(raw), "decoded": False,
            "received_utc": datetime.fromtimestamp(wall / 1e9, timezone.utc).isoformat()}
    preview = decode_preview(raw)
    if preview is not None:
        meta.update(decoded=True, source_stamp=preview.stamp, pose_hint=preview.pose_hint,
                    points=len(preview.points),
                    raster_ready=bool(preview.grid and preview.grid.raster_ready))
    return meta


def capture(client, namespace, endpoint, seconds, output):
    import pynng
    counts, frames = Counter(), []
    errors = []
    summary = None
    ready = False
    nng_bytes = ros_bytes = 0
    nng_dropped = ros_dropped = 0
    buf = b""
    with tempfile.TemporaryFile() as ros_log, zipfile.ZipFile(
            output, "x", compression=zipfile.ZIP_DEFLATED, compresslevel=1) as archive:
        channel = client.get_transport().open_session(timeout=7)
        try:
            with pynng.Sub0(recv_timeout=5, recv_max_size=MAX_FRAME,
                            recv_buffer_size=32) as sub:
                sub.subscribe(b"")
                sub.dial(endpoint, block=False)
                channel.exec_command(_remote_python(namespace, bridge_source(), (str(seconds),)))
                deadline = time.monotonic() + seconds + 35
                next_report = time.monotonic() + 5
                while time.monotonic() < deadline:
                    if channel.recv_stderr_ready():
                        errors.append(channel.recv_stderr(8192).decode("utf-8", "replace"))
                        errors = errors[-8:]
                    if channel.recv_ready():
                        chunk = channel.recv(65536)
                        wall, mono = time.time_ns(), time.monotonic_ns()
                        buf += chunk
                        while b"\n" in buf:
                            line, buf = buf.split(b"\n", 1)
                            if not line.startswith(PREFIX.encode()):
                                continue
                            obj = json.loads(line[len(PREFIX):])
                            obj.update(pc_wall_ns=wall, pc_monotonic_ns=mono)
                            kind = obj.get("type")
                            if kind == "ready":
                                if obj.get("namespace") != namespace:
                                    raise RuntimeError("Unexpected ROS namespace")
                                ready = True
                                print("ROS ready; recording for %s seconds" % seconds, flush=True)
                            elif kind == "done":
                                summary = obj
                            elif kind == "sample":
                                counts[obj["topic"]] += 1
                            encoded = (json.dumps(obj, separators=(",", ":")) + "\n").encode()
                            if ros_bytes + len(encoded) <= MAX_ROS_BYTES:
                                ros_log.write(encoded)
                                ros_bytes += len(encoded)
                            else:
                                ros_dropped += 1
                        if len(buf) > MAX_LINE:
                            raise RuntimeError("Oversized ROS record")
                    try:
                        raw = sub.recv()
                    except pynng.Timeout:
                        raw = None
                    if raw is not None:
                        wall, mono = time.time_ns(), time.monotonic_ns()
                        if nng_bytes + len(raw) <= MAX_NNG_BYTES and len(frames) < 10000:
                            seq = len(frames) + 1
                            meta = frame_metadata(raw, seq, wall, mono)
                            name = "frame_%08d.bin" % seq
                            archive.writestr(name, raw)
                            meta["file"] = name
                            frames.append(meta)
                            nng_bytes += len(raw)
                        else:
                            nng_dropped += 1
                    if summary is not None:
                        break
                    if channel.exit_status_ready() and not channel.recv_ready():
                        break
                    if time.monotonic() >= next_report:
                        print("ROS samples:", sum(counts.values()), "NNG frames:", len(frames), flush=True)
                        next_report += 5
        except KeyboardInterrupt:
            print("Interrupted; saving partial recording.")
        except Exception as exc:
            errors.append(str(exc))
        finally:
            channel.close()
            ros_log.seek(0)
            with archive.open("ros.jsonl", "w") as member:
                while True:
                    data = ros_log.read(65536)
                    if not data:
                        break
                    member.write(data)
            manifest = {
                "format": "unknown", "endpoint": endpoint, "namespace": namespace,
                "duration_requested": seconds, "ros_ready": ready,
                "ros_finished": summary is not None, "ros_counts": dict(counts),
                "ros_summary": summary, "ros_over_cap": ros_dropped,
                "nng_over_cap": nng_dropped, "frames": frames,
                "raster_frames": sum(bool(f.get("raster_ready")) for f in frames),
                "errors": errors,
                "note": "PC receipt times are common-clock estimates, not source synchronization. "
                        "ROS map/cloud payloads omitted; coordinate frames unverified.",
            }
            archive.writestr("manifest.json", json.dumps(manifest, indent=2))
    print("Saved:", output)
    print("ROS:", dict(counts), "NNG:", len(frames), "rasters:", manifest["raster_frames"])
    print("Complete ROS capture:", manifest["ros_finished"], "Errors:", errors)
    return manifest


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seconds", type=int, default=60, choices=range(1, 181), metavar="1..180")
    parser.add_argument("--output", type=Path, default=Path("kuka_mapping_diagnostic.zip"))
    args = parser.parse_args()
    import paramiko
    settings = load_connection_settings()
    if args.output.exists():
        parser.error("Output already exists; choose a new --output")
    password = settings.password_for(settings.robot_host, settings.ssh_user, settings.ros_namespace)
    if password is None:
        password = getpass.getpass("SSH password (blank for key): ") or None
    with paramiko.SSHClient() as client:
        client.load_system_host_keys()
        known = Path.home() / ".ssh" / "known_hosts"
        if known.exists():
            client.load_host_keys(str(known))
        client.set_missing_host_key_policy(paramiko.RejectPolicy())
        client.connect(settings.robot_host, username=settings.ssh_user, password=password,
                       timeout=7, banner_timeout=7, auth_timeout=10)
        result = capture(client, settings.ros_namespace, "tcp://%s:5573" % settings.robot_host,
                         args.seconds, args.output)
        if not result["ros_finished"]:
            raise SystemExit(1)


if __name__ == "__main__":
    main()
