import inspect
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import readiness_bridge
from readiness import checks, mapping_comparison, STATUS_FIELDS, BATTERY_FIELDS, WHEELS
from bench_pulse import permit
from rcm_state import decode_state, PREFIX
from rcm_state_panel import report_text
from readiness_panel import request


def example():
    s={f:v for f,v,_ in STATUS_FIELDS}
    s.update({f:0. for f,_ in WHEELS})
    s["motion_state"]=0
    b={f:v for f,v,_ in BATTERY_FIELDS}
    b.update(voltage=48.,percentage=80.)
    return s,b


def assess(s,b):
    return checks({"status":(s,9.9),"battery":(b,9.)},10.)


class ReadinessTests(unittest.TestCase):
    def test_all_telemetry_checks_match_worker(self):
        s,b=example()
        self.assertIsNone(permit(SimpleNamespace(**s),SimpleNamespace(**b),.1,1,1,1))
        self.assertTrue(all(r.state=="ok" for r in assess(s,b)))
        for field,v in s.items():
            a=dict(s)
            a[field]=not v if type(v) is bool else v+5
            self.assertIsNotNone(permit(SimpleNamespace(**a),SimpleNamespace(**b),.1,1,1,1))
            self.assertIn("status."+field,[r.field for r in assess(a,b) if r.state=="blocked"])
        for field,v in b.items():
            a=dict(b)
            a[field]=v+100
            self.assertIsNotNone(permit(SimpleNamespace(**s),SimpleNamespace(**a),.1,1,1,1))
            self.assertIn("battery."+field,[r.field for r in assess(s,a) if r.state=="blocked"])

    def test_simultaneous_and_stale(self):
        s,b=example()
        s["error_type"]=1024
        b["percentage"]=24
        b["charge_status"]=1
        self.assertEqual({r.field for r in assess(s,b) if r.state=="blocked"},
                         {"status.error_type","battery.percentage","battery.charge_status"})
        self.assertTrue(all(r.state=="unknown" for r in checks({"status":(s,1),"battery":(b,1)},10)))
        s["mode"]=True
        self.assertIn("status.mode",[r.field for r in assess(s,b) if r.state=="unknown"])

    def test_empty_map_not_ready(self):
        report=decode_state(PREFIX+b"\x0a\x00\x22\x00")
        self.assertTrue(report["mapping"]["wire_empty"])
        self.assertIn("пустой",report_text(report))
        ros=({"module_status":1,"app_id":6,"progress":0.},9)
        snap={"report":report,"report_age":1}
        self.assertEqual(mapping_comparison(ros,snap,10)[0],"mismatch")
        self.assertEqual(mapping_comparison(ros,snap,20)[0],"unknown")
        self.assertEqual(mapping_comparison(ros,dict(snap,report_age=4),10)[0],"unknown")
        self.assertEqual(mapping_comparison((ros[0],3),snap,10)[0],"unknown")

    def test_active_comparison(self):
        report=decode_state(PREFIX+b"\x22\x02\x08\x01")
        self.assertFalse(report["mapping"]["wire_empty"])
        snap={"report":report,"report_age":1}
        self.assertEqual(mapping_comparison(({"module_status":1},9),snap,10)[0],"consistent")
        self.assertEqual(mapping_comparison(({"module_status":0},9),snap,10)[0],"mismatch")
        self.assertEqual(mapping_comparison(({"module_status":1,"error_info":"bad"},9),snap,10)[0],"error")

    def test_status_request_only(self):
        src=inspect.getsource(readiness_bridge)
        for word in ("MappingControlService","create_publisher","cmd_vel.Request","set_parameters"):
            self.assertNotIn(word,src)
        ch=Mock()
        ch.recv_ready.side_effect=[True,False]
        ch.recv.return_value=b'KUKA_READINESS {"status":{"module_status":1},"graph":{}}\n'
        ch.recv_stderr_ready.return_value=False
        ch.exit_status_ready.return_value=True
        ch.recv_exit_status.return_value=0
        reader=Mock(namespace="/robot")
        reader.open_control_channel.return_value=ch
        self.assertEqual(request(reader)["status"]["module_status"],1)
        self.assertIn("MappingModuleStatus",ch.exec_command.call_args.args[0])
        self.assertNotIn("MappingControlService",ch.exec_command.call_args.args[0])
        ch.close.assert_called_once()
