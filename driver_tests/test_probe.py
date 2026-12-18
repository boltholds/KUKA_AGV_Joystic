"""Contract test with a mocked ROS graph, not a live ROS installation."""
import io
import sys
import types
import unittest
from contextlib import redirect_stdout
from unittest.mock import patch
from kuka_driver.ros_probe import probe

class ProbeTests(unittest.TestCase):
    def test_receive_only(self):
        class Message:
            def __getattr__(self, key):
                return 0
            def get_fields_and_field_types(self):
                return {"test": "int32"}
        class Node:
            def __init__(self):
                self.topics = []
                self.destroyed = False
            def create_subscription(self, cls, topic, callback, qos):
                self.topics.append(topic)
                callback(cls())
            def count_subscribers(self, topic):
                return 1
            def destroy_node(self):
                self.destroyed = True
            # Deliberately no publisher creation or service API.
        n = Node()
        ros = types.ModuleType("rclpy")
        ros.init = lambda **kwargs: None
        ros.create_node = lambda name: n
        ros.ok = lambda: False
        ros.shutdown = lambda: None
        qos = types.ModuleType("rclpy.qos")
        qos.QoSProfile = lambda **kwargs: kwargs
        qos.ReliabilityPolicy = types.SimpleNamespace(BEST_EFFORT=1)
        qos.DurabilityPolicy = types.SimpleNamespace(VOLATILE=1)
        nav = types.ModuleType("nav_interfaces")
        msg = types.ModuleType("nav_interfaces.msg")
        for cls in ("RobotStatus", "BatteryInfo", "RemoteControl", "RemoteControlData"):
            setattr(msg, cls, Message)
        output = io.StringIO()
        with patch.dict(sys.modules, {"rclpy": ros, "rclpy.qos": qos,
                                      "nav_interfaces": nav, "nav_interfaces.msg": msg}):
            with redirect_stdout(output):
                self.assertEqual(probe("/test", 0.1, True), 0)
        self.assertEqual(n.topics, ["/test/status", "/test/battery", "/test/cmd_vel", "/test/remoteControlTopic"])
        self.assertTrue(n.destroyed)
        self.assertIn('"command_messages_sent": 0', output.getvalue())

if __name__ == "__main__":
    unittest.main()
