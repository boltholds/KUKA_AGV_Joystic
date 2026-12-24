import unittest
from datetime import datetime, timezone, timedelta
from work_mode import reported_mode


class WorkModeTests(unittest.TestCase):
    def setUp(self):
        self.wall = datetime(2026, 12, 23, tzinfo=timezone.utc)
        self.now = 100.
        self.serial = "1591131"

    def ros(self, status=14, age=0, serial=1591131):
        return {"app_running_status": ({"device_number":serial, "device_status":status}, self.now-age)}

    def mqtt(self, mode="AUTOMATIC", age=0, retained=False, source_age=0, serial="1591131"):
        return {"state": ({"manufacturer":"kuka", "serialNumber":serial, "operatingMode":mode,
                           "timestamp":(self.wall-timedelta(seconds=source_age)).isoformat()},
                          retained, self.now-age)}

    def mode(self, ros=None, mqtt=None):
        return reported_mode(ros or {}, mqtt or {}, self.serial, self.now, self.wall)[0]

    def test_confirmed_manual(self):
        self.assertEqual(self.mode(self.ros()), "MANUAL")

    def test_other_ros_status_not_automatic(self):
        for status in (0, 1, 2, 3, 7, 0x85, 0x151, "14", None):
            self.assertEqual(self.mode(self.ros(status)), "UNKNOWN")

    def test_stale_or_other_robot_ros(self):
        self.assertEqual(self.mode(self.ros(age=6)), "UNKNOWN")
        self.assertEqual(self.mode(self.ros(serial=123)), "UNKNOWN")

    def test_fresh_vda_modes(self):
        for mode in ("AUTOMATIC","MANUAL","SEMIAUTOMATIC","SERVICE","TEACHIN"):
            self.assertEqual(self.mode(mqtt=self.mqtt(mode)), mode)

    def test_vda_stale_retained_other_or_future(self):
        for mqtt in (self.mqtt(age=76),self.mqtt(retained=True),
                     self.mqtt(source_age=76),self.mqtt(source_age=-11),
                     self.mqtt(serial="123"),self.mqtt(mode="unsupported")):
            self.assertEqual(self.mode(mqtt=mqtt), "UNKNOWN")

    def test_vda_conflict(self):
        self.assertEqual(self.mode(self.ros(),self.mqtt()), "CONFLICT")
        self.assertEqual(self.mode(self.ros(),self.mqtt("MANUAL")), "MANUAL")

    def test_offline_state_ignored(self):
        mqtt=self.mqtt()
        for state in ("OFFLINE","CONNECTIONBROKEN"):
            mqtt["connection"]=({"serialNumber":self.serial,"connectionState":state},True,100)
            self.assertEqual(self.mode(mqtt=mqtt), "UNKNOWN")
            self.assertEqual(self.mode(self.ros(),mqtt), "MANUAL")

    def test_missing_and_invalid_timestamp(self):
        mqtt=self.mqtt()
        for stamp in (None, "not-a-date", "2026-12-23T00:00:00"):
            mqtt["state"][0]["timestamp"]=stamp
            self.assertEqual(self.mode(mqtt=mqtt), "UNKNOWN")

    def robot_status(self, mode, age=0):
        return {"status": ({"mode":mode}, self.now-age)}

    def test_controller_mode_enum(self):
        for raw, expected in ((0,"AUTOMATIC"),(1,"MANUAL"),(2,"MANUAL"),
                              (3,"DEBUG"),(4,"T2"),(5,"T1")):
            self.assertEqual(self.mode(self.robot_status(raw)), expected)

    def test_controller_stale_invalid_and_mismatched_robot(self):
        for raw in (6, -1, True, "0", None):
            self.assertEqual(self.mode(self.robot_status(raw)), "UNKNOWN")
        self.assertEqual(self.mode(self.robot_status(0,age=3)), "UNKNOWN")
        self.assertEqual(self.mode({**self.robot_status(0), **self.ros(serial=123)}), "UNKNOWN")

    def test_controller_conflicts_are_explicit(self):
        self.assertEqual(self.mode({**self.robot_status(0), **self.ros()}), "CONFLICT")
        self.assertEqual(self.mode(self.robot_status(2),self.mqtt()), "CONFLICT")
        self.assertEqual(self.mode(self.robot_status(0),self.mqtt()), "AUTOMATIC")
        self.assertEqual(self.mode({**self.robot_status(0), **self.ros(age=6)}), "AUTOMATIC")

    def test_controller_automatic_independent_of_mqtt_offline(self):
        mqtt=self.mqtt()
        mqtt["connection"]=({"serialNumber":self.serial,"connectionState":"OFFLINE"},True,100)
        self.assertEqual(self.mode(self.robot_status(0),mqtt), "AUTOMATIC")
