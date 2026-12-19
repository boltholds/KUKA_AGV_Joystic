"""Offline diagnostic tests, no network or ROS runtime required."""
from array import array
import json
import unittest
from ros_telemetry import DEFAULT_NS, parse_line, remote_command, summary
from ros_telemetry_bridge import clean, message_to_json
from kuka_joystick import display


class ROSTelemetryTests(unittest.TestCase):
    def sample(self, **overrides):
        obj = {"type": "sample", "topic": "status", "data": {"mode": 2, "fused_v": 0.0},
               "sample_age": .1}
        obj.update(overrides)
        return b"KUKA_TELEMETRY " + json.dumps(obj).encode()

    def test_parse(self):
        self.assertEqual(parse_line(self.sample())["data"]["mode"], 2)
        for item in (b"unrelated log", b"KUKA_TELEMETRY {", self.sample(topic="cmd_vel"),
                     self.sample(data=[]), self.sample(sample_age=-1),
                     self.sample(sample_age=float("nan")), self.sample(topic=[])):
            self.assertIsNone(parse_line(item))

    def test_robot_sample_clock_and_sequence(self):
        self.assertEqual(parse_line(self.sample(sample_time=123.4,sequence=1))["sequence"],1)
        for item in (self.sample(sample_time=123.4),self.sample(sample_time=-1,sequence=1),self.sample(sample_time=123.4,sequence=0),self.sample(sample_time=123.4,sequence=True)):
            self.assertIsNone(parse_line(item))

    def test_freshness_and_unknown(self):
        data = {"status": ({"mode": 2, "localizer_normal": False, "fused_v": 0.0}, 10)}
        result = summary(data, 20, display)
        for expected in ("STALE", "Mode (raw): 2", "Linear velocity: 0 m/s",
                         "Position not localized", "battery: waiting for data"):
            self.assertIn(expected, result)
        self.assertIn("recent", summary(data, 11, display))

    def test_battery_preserves_field_names(self):
        result = summary({"battery": ({"vendor_charge": 0}, 5)}, 6, display)
        self.assertIn("vendor_charge: 0", result)

    def test_read_only_command(self):
        cmd = remote_command(DEFAULT_NS)
        self.assertIn("docker exec -i ros2runtime", cmd)
        self.assertIn("ROS_DOMAIN_ID=42", cmd)
        self.assertIn("create_subscription", cmd)
        self.assertNotIn("create_publisher", cmd)
        self.assertNotIn("create_client", cmd)
        with self.assertRaises(ValueError):
            remote_command("/bad; touch file")

    def test_kuka_host_library_paths(self):
        cmd = remote_command(DEFAULT_NS)
        self.assertIn("/catkin_ws/host/usr/lib/linux-gnu", cmd)
        self.assertIn("/catkin_ws/host/lib/linux-gnu", cmd)
        self.assertIn("/catkin_ws/host/usr/lib/linux-gnu/blas", cmd)
        self.assertIn("/catkin_ws/host/usr/lib/linux-gnu/lapack", cmd)
        self.assertIn("${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}", cmd)

    def test_ros_serializer_without_numpy(self):
        class FakeMessage:
            def __init__(self, **fields):
                self.__dict__.update(fields)

            def get_fields_and_field_types(self):
                return {name: "test" for name in self.__dict__}

        class ArrayLike:
            def tolist(self):
                return [1.0, float("nan")]

        data = FakeMessage(
            ok=False, battery=0, pose=FakeMessage(x=2.5), values=array("i", [1, 2]),
            raw=b"\x00\xff", fixed=ArrayLike()
        )
        self.assertEqual(message_to_json(data), {
            "ok": False, "battery": 0, "pose": {"x": 2.5}, "values": [1, 2],
            "raw": [0, 255], "fixed": [1.0, None]
        })
        with self.assertRaises(TypeError):
            message_to_json(object())

    def test_clean_nonfinite(self):
        self.assertEqual(clean({"v": [float("inf"), 0]}), {"v": [None, 0]})
