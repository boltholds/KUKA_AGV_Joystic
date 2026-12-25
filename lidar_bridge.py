"""Temporary read-only bridge inside ros2runtime; no publishers/services."""
import base64
import json
import math
import os
import struct
import sys
import threading
import time
from contextlib import ExitStack

PREFIX = "KUKA_LIDAR "
NAMES = {"front": "scan_to_map", "rear": "scan_rear_to_map"}
SIZE = 64096
OFFSET = 48
HEADER = struct.Struct("<IIQ7fI")


def snapshot(fd):
    # No writer lock is acquired: double identical reads are a best-effort
    # consistency check, not an atomic snapshot guarantee.
    for _ in range(3):
        a = os.pread(fd, SIZE, 0)
        b = os.pread(fd, SIZE, 0)
        if a != b or len(a) != SIZE:
            continue
        _, _, stamp, *_, count = HEADER.unpack_from(a, OFFSET)
        if not stamp or not 1 <= count <= 8000:
            continue
        begin = OFFSET + 48
        intensity = OFFSET + 32048
        compact = a[OFFSET:begin] + a[begin:begin+4*count] + a[intensity:intensity+4*count]
        return base64.b64encode(compact).decode("ascii")
    return None


def main():
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from nav_interfaces.msg import Odom
    ns = sys.argv[1]
    closed = threading.Event()
    last_ping = [time.monotonic()]

    def watch():
        try:
            for line in sys.stdin:
                if line.strip() == "ping":
                    last_ping[0] = time.monotonic()
        finally:
            closed.set()

    threading.Thread(target=watch, daemon=True).start()
    rclpy.init(args=[])
    node = rclpy.create_node("kuka_readonly_lidar_viewer")
    latest = [None]
    detector = {"result": None, "pose": None}

    def on_odom(msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        stamp = msg.header.stamp
        yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        values = [p.x, p.y, yaw]
        if all(math.isfinite(v) for v in values):
            latest[0] = {"stamp_ms": stamp.sec*1000 + stamp.nanosec/1e6,
                         "x": p.x, "y": p.y, "yaw": yaw,
                         "frame": msg.header.frame_id,
                         "child": msg.child_frame_id}

    sub = node.create_subscription(Odom, ns + "/odom_raw", on_odom, qos_profile_sensor_data)

    # Optional passive telemetry; never start the detector or tracking.
    def on_result(msg):
        obj = msg.object
        values = {k: float(getattr(obj, k)) for k in ("x", "y", "theta", "score")}
        if all(math.isfinite(v) for v in values.values()):
            detector["result"] = dict(values, received_ms=time.time_ns()/1e6)

    def on_pose(msg):
        values = {k: float(getattr(msg, k)) for k in
                  ("rotation_x", "rotation_y", "rotation_theta", "charging_x",
                   "charging_y", "charging_theta")}
        if all(math.isfinite(v) for v in values.values()):
            stamp = msg.header.stamp
            detector["pose"] = dict(values, received_ms=time.time_ns()/1e6,
                                    stamp_ms=stamp.sec*1000+stamp.nanosec/1e6,
                                    frame=msg.header.frame_id)

    try:
        from nav_interfaces.msg import ObjectResult, ObjectPose
        node.create_subscription(ObjectResult, ns+"/object_result", on_result, qos_profile_sensor_data)
        node.create_subscription(ObjectPose, ns+"/object_pose", on_pose, qos_profile_sensor_data)
    except (ImportError, AttributeError):
        pass
    try:
        with ExitStack() as stack:
            handles = {key: stack.enter_context(open("/dev/shm/kuka@" + name, "rb"))
                       for key, name in NAMES.items()}
            due = 0.0
            while rclpy.ok() and not closed.is_set() and time.monotonic()-last_ping[0] < 8:
                rclpy.spin_once(node, timeout_sec=0.02)
                now = time.monotonic()
                if now < due:
                    continue
                due = now + .2  # bounded 5 Hz diagnostic stream
                scans = {key: snapshot(f.fileno()) for key, f in handles.items()}
                record = {"schema": 1, "wall_ms": time.time_ns()/1e6,
                          "scans": scans, "odom": latest[0], "detector": detector}
                print(PREFIX + json.dumps(record, separators=(",", ":"), allow_nan=False), flush=True)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
