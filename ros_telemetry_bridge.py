"""Runs inside the existing ROS 2 container. Subscriptions only; no robot commands."""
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


def emit(record):
    print(PREFIX + json.dumps(clean(record), allow_nan=False, separators=(",", ":")), flush=True)


def main():
    import rclpy
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
    from rosidl_runtime_py.convert import message_to_ordereddict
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
        next_send = time.monotonic()
        while rclpy.ok() and not closed.is_set() and time.monotonic() - heartbeat[0] < 12:
            rclpy.spin_once(node, timeout_sec=0.1)
            now = time.monotonic()
            if now >= next_send:
                for kind, (received, message) in list(pending.items()):
                    del pending[kind]
                    try:
                        data = message_to_ordereddict(message)
                        emit({"type": "sample", "topic": kind, "data": data,
                              "sample_age": max(0, now - received)})
                    except (TypeError, ValueError, OverflowError) as exc:
                        print("Cannot serialize %s: %s" % (kind, exc), file=sys.stderr, flush=True)
                next_send = now + 0.5
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
