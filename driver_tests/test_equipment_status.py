import json
import unittest
from types import SimpleNamespace
from equipment_status import EquipmentMonitor
from ros_telemetry import parse_line, summary
from ros_telemetry_bridge import sample_key, TOPICS
from kuka_joystick import display


class EquipmentStatusTests(unittest.TestCase):
    def setUp(self):
        self.monitor = EquipmentMonitor()

    def states(self, now):
        return {name: state for name, state, _ in self.monitor.rows(now)}

    def test_multiple_devices(self):
        for part in ("laser_front", "laser_rear", "camera_3d_front"):
            self.monitor.observe("KeyPartStatus", {"part_name": part, "status": 1}, 10)
        states = self.states(11)
        self.assertEqual(states["Передний лидар"], "ok")
        self.assertEqual(states["Задний лидар"], "ok")
        self.assertEqual(states["Передняя 3D-камера"], "ok")
        self.assertEqual(states["Задняя 3D-камера"], "missing")
        self.assertEqual(self.states(31)["Передний лидар"], "stale")

    def test_conflict_and_laser_code(self):
        self.monitor.observe("KeyPartStatus", {"part_name": "laser_front", "status": 1}, 10)
        self.monitor.observe("keypart", {"part_name": "laser_front", "status": 3}, 11)
        self.assertEqual(self.states(12)["Передний лидар"], "conflict")
        self.assertIn("не отвечает на ping", self.monitor.report(12, {}))
        self.assertEqual(self.states(31)["Передний лидар"], "fault")
        self.monitor.reset()
        self.assertEqual(self.states(31)["Передний лидар"], "missing")

    def test_camera_and_unknown(self):
        self.monitor.observe("camera", {"camera_sn": "a", "is_normal": False}, 10)
        self.monitor.observe("camera", {"camera_sn": "b", "is_normal": True}, 11)
        self.monitor.observe("keypart", {"part_name": "camera_vision_up", "status": True}, 11)
        states = self.states(12)
        self.assertEqual(states["Камера SN a"], "fault")
        self.assertEqual(states["Камера SN b"], "ok")
        self.assertEqual(states["Верхняя камера машинного зрения"], "unknown")

    def test_bumper_and_stale_status(self):
        records = {"status": ({"touch_edge_on": 2, "motor_enabled": True, "emergency_on": False}, 10)}
        report = self.monitor.report(11, records)
        self.assertIn("Передний бампер: не сработал", report)
        self.assertIn("Задний бампер: сработал", report)
        self.assertNotIn("Задний бампер:", self.monitor.report(16, records))
        self.assertIn("данные устарели", self.monitor.report(16, records))

    def test_bridge_device_identity(self):
        a = sample_key("KeyPartStatus", SimpleNamespace(part_name="laser_front"))
        b = sample_key("KeyPartStatus", SimpleNamespace(part_name="laser_rear"))
        self.assertNotEqual(a, b)
        self.assertEqual(sample_key("status", object()), ("status", ""))
        self.assertIsNone(sample_key("camera", SimpleNamespace(camera_sn="")))
        self.assertEqual(TOPICS["camera"], "CameraException")

    def test_reader_and_summary_accept_new_topics(self):
        for topic in ("KeyPartStatus", "keypart", "camera"):
            line = b"KUKA_TELEMETRY " + json.dumps({"type":"sample","topic":topic,"data":{}, "sample_age":0}).encode()
            self.assertIsNotNone(parse_line(line))
            self.assertIn("Latest report only", summary({topic: ({}, 10)}, 11, display))

    def test_old_report_cannot_overwrite_new(self):
        self.monitor.observe("keypart", {"part_name": "laser_front", "status": 2}, 12)
        self.monitor.observe("keypart", {"part_name": "laser_front", "status": 1}, 10)
        self.assertEqual(self.states(12)["Передний лидар"], "fault")
