"""Finite-duration ROS Foxy diagnostic subscriber; no robot commands."""
import json
import sys
import time
from collections import Counter

TOPICS = {
    "odom_raw": ("nav_interfaces", "Odom"),
    "imu_raw": ("sensor_msgs", "Imu"),
    "localizer_pose": ("nav_interfaces", "LocalizerPose"),
    "localizer_pose_ext": ("nav_interfaces", "LocalizerPoseExt"),
    "status": ("nav_interfaces", "RobotStatus"),
    "app_running_status": ("nav_interfaces", "AppRunningStatus"),
    "base_control_status": ("nav_interfaces", "BaseControlStatus"),
    "robot_pose": ("geometry_msgs", "PoseStamped"),
    "map_raw": ("nav_msgs", "OccupancyGrid"),
    "pointcloud_in_map": ("sensor_msgs", "PointCloud"),
}
PREFIX = "KUKA_CAPTURE "


def main():
    import importlib
    import rclpy
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
    # Serializer is prepended by the desktop launcher.
    namespace, seconds = sys.argv[1], int(sys.argv[2])
    if not 1 <= seconds <= 180:
        raise ValueError("Invalid duration")
    rclpy.init(args=[])
    node = rclpy.create_node("kuka_mapping_diagnostic_recorder")
    counts, dropped = Counter(), Counter()
    subscriptions = []

    def emit(obj):
        print(PREFIX + json.dumps(obj, separators=(",", ":"), allow_nan=False), flush=True)

    def callback(topic):
        def receive(msg):
            wall, mono = time.time_ns(), time.monotonic_ns()
            counts[topic] += 1
            try:
                # Large ROS map/cloud messages retain metadata and explicitly
                # flag omitted payloads. Raw NNG frames are captured separately.
                if topic == "map_raw":
                    data = {"header": message_to_json(msg.header),
                            "info": message_to_json(msg.info), "cells": len(msg.data),
                            "payload_omitted": True}
                elif topic == "pointcloud_in_map":
                    data = {"header": message_to_json(msg.header),
                            "point_count": len(msg.points), "payload_omitted": True}
                else:
                    data = message_to_json(msg)
                emit({"type": "sample", "topic": topic, "sequence": counts[topic],
                      "robot_wall_ns": wall, "robot_monotonic_ns": mono, "data": data})
            except (TypeError, ValueError, OverflowError):
                dropped[topic] += 1
        return receive

    try:
        qos = QoSProfile(depth=30, reliability=ReliabilityPolicy.BEST_EFFORT,
                         durability=DurabilityPolicy.VOLATILE)
        for topic, (package, name) in TOPICS.items():
            cls = getattr(importlib.import_module(package + ".msg"), name)
            subscriptions.append(node.create_subscription(
                cls, namespace + "/" + topic, callback(topic), qos))
        emit({"type": "ready", "namespace": namespace, "robot_wall_ns": time.time_ns()})
        deadline = time.monotonic() + seconds
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
        emit({"type": "done", "counts": dict(counts), "serialization_dropped": dict(dropped)})
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
