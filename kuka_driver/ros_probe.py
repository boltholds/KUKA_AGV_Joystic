"""Live ROS 2 receive-only adapter. No publisher or service client is created."""
import json
import time

DEFAULT_NS = "/robot"

def probe(namespace=DEFAULT_NS, seconds=6.0, capture=False):
    import rclpy
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
    from nav_interfaces.msg import RobotStatus, BatteryInfo, RemoteControl, RemoteControlData

    namespace = namespace.rstrip("/")
    rclpy.init(args=[])
    node = rclpy.create_node("techvill_kuka_readonly")
    qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT,
                     durability=DurabilityPolicy.VOLATILE)
    statuses = ("mode", "amr_ready", "amr_readytomove", "motor_enabled",
                "amr_pause", "emergency_on", "sleeping", "amr_lowpower",
                "amr_offlinestate", "battery48v_on", "error_code", "error_type")
    batteries = ("charge_status", "charge_station_status", "percentage",
                 "voltage", "error_code", "temperature")
    old = {}
    seen = set()

    def subscribe(suffix, cls, fields=None):
        def receive(msg):
            payload = {key: getattr(msg, key) for key in
                       (fields or msg.get_fields_and_field_types())}
            seen.add(suffix)
            if old.get(suffix) != payload:
                print(json.dumps({"topic": suffix, "data": payload},
                                 ensure_ascii=False), flush=True)
                old[suffix] = payload
        node.create_subscription(cls, namespace + suffix, receive, qos)

    try:
        subscribe("/status", RobotStatus, statuses)
        subscribe("/battery", BatteryInfo, batteries)
        if capture:
            subscribe("/cmd_vel", RemoteControl)
            subscribe("/remoteControlTopic", RemoteControlData)
        deadline = time.monotonic() + seconds
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
        print(json.dumps({"seen": sorted(seen),
                          "cmd_vel_subscribers": node.count_subscribers(namespace + "/cmd_vel"),
                          "command_messages_sent": 0}, ensure_ascii=False))
        return 0 if {"/status", "/battery"} <= seen else 2
    finally:
        node.destroy_node()
        rclpy.shutdown()
