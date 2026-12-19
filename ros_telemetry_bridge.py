"""Runs inside the existing ROS 2 container. Subscriptions only; no robot commands."""
from array import array
import json
import math
import sys
import threading
import time

PREFIX = "KUKA_TELEMETRY "
TOPICS = {
    "status": "RobotStatus",
    "base_control_status": "BaseControlStatus",
    "battery": "BatteryInfo",
    "localizer_pose": "LocalizerPose",
    "app_running_status": "AppRunningStatus",
}


def clean(value):
    if isinstance(value, float) and not math.isfinite(value):
        return None
    if isinstance(value, dict):
        return {k: clean(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [clean(v) for v in value]
    return value


def message_to_json(value):
    """Walk generated ROS messages without importing rosidl's NumPy converter."""
    if value is None or isinstance(value, (str, bool, int, float)):
        return clean(value)
    fields = getattr(value, "get_fields_and_field_types", None)
    if callable(fields):
        return {name: message_to_json(getattr(value, name)) for name in fields()}
    if isinstance(value, (list, tuple, array, bytes, bytearray)):
        return [message_to_json(item) for item in value]
    # Some generated fixed-length ROS arrays use NumPy. No NumPy import here.
    tolist = getattr(value, "tolist", None)
    if callable(tolist):
        return message_to_json(tolist())
    raise TypeError("Unsupported ROS field type: " + type(value).__name__)


def emit(record):
    print(PREFIX + json.dumps(clean(record), allow_nan=False, separators=(",", ":")), flush=True)


def main():
    import rclpy
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
    from nav_interfaces import msg

    # End the temporary reader if the SSH client stops sending heartbeats.
    heartbeat = [time.monotonic()]
    closed = threading.Event()

    def watch():
        try:
            for line in sys.stdin:
                if line.strip() == "ping":
                    heartbeat[0] = time.monotonic()
        finally:
            closed.set()

    threading.Thread(target=watch, daemon=True).start()
    namespace = sys.argv[1]
    rclpy.init(args=[])
    node = rclpy.create_node("kuka_lab_telemetry_reader")
    pending = {}
    subscriptions = []

    def callback(kind):
        def receive(message):
            pending[kind] = (time.monotonic(), message)
        return receive

    try:
        # BEST_EFFORT subscriptions can receive both reliable and best-effort publishers.
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                         durability=DurabilityPolicy.VOLATILE)
        for kind, type_name in TOPICS.items():
            subscriptions.append(node.create_subscription(
                getattr(msg, type_name), namespace + "/" + kind, callback(kind), qos))
        emit({"type": "ready", "namespace": namespace})
        next_send = {kind: time.monotonic() for kind in TOPICS}
        sequence = {kind: 0 for kind in TOPICS}
        while rclpy.ok() and not closed.is_set() and time.monotonic() - heartbeat[0] < 12:
            rclpy.spin_once(node, timeout_sec=0.1)
            now = time.monotonic()
            for kind, (received, message) in list(pending.items()):
                if now < next_send[kind]:
                    continue
                del pending[kind]
                next_send[kind] = now + (.1 if kind == 'status' else .5)
                sequence[kind] += 1
                try:
                    data = message_to_json(message)
                    emit({"type": "sample", "topic": kind, "data": data,
                          "sample_age": max(0, now - received),
                          "sample_time": received, "sequence": sequence[kind]})
                except (TypeError, ValueError, OverflowError) as exc:
                    print("Cannot serialize %s: %s" % (kind, exc), file=sys.stderr, flush=True)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
