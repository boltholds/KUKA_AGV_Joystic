"""Synthetic VDA telemetry fixtures; never contacts a broker."""
import json
import unittest
from datetime import datetime, timezone
from kuka_joystick import decode_telemetry, freshness, telemetry_summary

class TelemetryTests(unittest.TestCase):
    def setUp(self):
        self.base = "uagv/v2/kuka/123/"
        self.now = datetime(2026, 12, 17, 14, 0, tzinfo=timezone.utc)
        self.state = {
            "version": "1.1.0", "serialNumber": "123", "timestamp": "2026-12-17T14:00:00Z",
            "operatingMode": "MANUAL", "driving": False, "paused": False,
            "batteryState": {"batteryCharge": 0, "charging": False, "batteryVoltage": 48.0},
            "agvPosition": {"x": 0.0, "y": 2.5, "theta": 0.0, "positionInitialized": False, "mapId": "test"},
            "velocity": {"vx": 0, "omega": 0}, "errors": [],
            "safetyState": {"eStop": "AUTOACK", "fieldViolation": False}
        }

    def test_selected_robot_and_topic(self):
        payload=json.dumps(self.state).encode()
        self.assertEqual(decode_telemetry(self.base+"state",payload,"123"),("state",self.state))
        for topic in (self.base+"order",self.base+"instantActions","uagv/v2/kuka/999/state"):
            self.assertIsNone(decode_telemetry(topic,payload,"123"))
        self.assertIsNone(decode_telemetry(self.base+"state",b'{"serialNumber":"999"}',"123"))

    def test_bad_json(self):
        for payload in (b"[]",b"null",b"{",b"\xff",b"x"*2_000_001):
            self.assertIsNone(decode_telemetry(self.base+"state",payload,"123"))

    def test_zero_bool_and_missing(self):
        result=telemetry_summary({"state":(self.state,False,10)},11,self.now)
        for expected in ("battery: 0%", "driving: no", "localized: no", "vx=0", "vy=—", "errors: 0"):
            self.assertIn(expected,result)

    def test_retained_and_stale(self):
        self.assertIn("RETAINED",freshness("state",self.state,True,10,10,self.now))
        self.assertIn("STALE",freshness("state",self.state,False,10,90,self.now))
        self.assertIn("STALE",freshness("state",dict(self.state,timestamp="2026-12-16T14:00:00Z"),False,10,10,self.now))
        self.assertIn("clock ahead",freshness("state",dict(self.state,timestamp="2026-12-18T14:00:00Z"),False,10,10,self.now))

    def test_missing_and_invalid_nested_fields(self):
        result=telemetry_summary({"state":({"batteryState":[],"errors":None},False,10)},10,self.now)
        self.assertIn("timestamp unverified",result)
        self.assertIn("battery: —",result)
        self.assertIn("errors: —",result)

    def test_connection_retained(self):
        result=telemetry_summary({"connection":({"connectionState":"ONLINE"},True,10)},10,self.now)
        self.assertIn("reported connection: ONLINE",result)
        self.assertIn("not live",result)

if __name__ == "__main__":
    unittest.main()
