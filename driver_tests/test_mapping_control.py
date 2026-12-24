import base64
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import Mock, patch
import zipfile

from mapping_service_bridge import permit, validate, conflicts, read_named_files, PREFIX
from mapping_client import unpack_files, save_files, pgm_preview, request


class MappingControlTests(unittest.TestCase):
    def test_permit_only_observed_states_and_no_overwrite(self):
        idle = {"module_status":0,"app_id":0,"error_info":""}
        active = {"module_status":1,"app_id":1,"error_info":""}
        permit("start",idle,1,[])
        permit("stop",active,1,[])
        permit("generate",idle,1,[])
        for action,state,app,existing in (
            ("start",active,1,[]), ("stop",active,2,[]),
            ("generate",active,1,[]), ("generate",dict(idle,module_status=2),1,[]),
            ("start",idle,1,["map.pgm"]), ("generate",idle,1,["map.yaml"]),
            ("start",dict(idle,error_info="error"),1,[]),
        ):
            with self.subTest(action=action,state=state), self.assertRaises(RuntimeError):
                permit(action,state,app,existing)

    def test_validated_names_and_ids(self):
        validate("TechVill_Lab_01",1,1)
        for args in (("../map",1,1), ("bad/name",1,1), ("a",0,1), ("a",1,65536), ("a",True,1)):
            with self.assertRaises(ValueError):
                validate(*args)

    def test_native_export_exact_name_and_no_symlink(self):
        with tempfile.TemporaryDirectory() as d:
            folder=Path(d)
            (folder/"room.pgm").write_bytes(b"native")
            (folder/"other.yaml").write_text("private")
            (folder/"ROOM.custom").write_text("collision")
            self.assertEqual(conflicts("room",folder),["ROOM.custom","room.pgm"])
            result={"ok":True,"files":read_named_files("room",folder)}
            self.assertEqual(unpack_files("room",result),{"room.pgm":b"native"})
            (folder/"room.yaml").symlink_to(folder/"other.yaml")
            with self.assertRaises(OSError):
                read_named_files("room",folder)

    def test_zip_no_overwrite(self):
        with tempfile.TemporaryDirectory() as d:
            path=Path(d)/"room.zip"
            save_files(path,{"room.pgm":b"native"})
            with zipfile.ZipFile(path) as z:
                self.assertEqual(z.read("room.pgm"),b"native")
            with self.assertRaises(FileExistsError):
                save_files(path,{"room.pgm":b"bad"})

    def test_preview_pgm_binary_pixels_and_header(self):
        source=b"P5\n# comment\n2 2\n255\n"+bytes([10,32,128,255])
        self.assertEqual(pgm_preview(source),b"P5\n2 2\n255\n"+bytes([10,32,128,255]))
        self.assertEqual(pgm_preview(source,limit=1),b"P5\n1 1\n255\n\x0a")
        for bad in (b"P5\n2 2\n255\n\x01", b"P5\n999999 999999\n255\n"):
            with self.assertRaises(ValueError): pgm_preview(bad)

    def test_reject_unexpected_export_filename(self):
        with self.assertRaises(ValueError):
            unpack_files("room",{"ok":True,"files":{"../room.pgm":base64.b64encode(b"a").decode()}})

    def test_worker_reuses_channel(self):
        line=(PREFIX+json.dumps({"ok":True,"status":{"module_status":0}})+"\n").encode()
        ch=Mock(recv_ready=Mock(side_effect=[True,False]),recv=Mock(return_value=line),
                recv_stderr_ready=Mock(return_value=False),exit_status_ready=Mock(return_value=True),
                recv_exit_status=Mock(return_value=0))
        reader=Mock(namespace="/ns",open_control_channel=Mock(return_value=ch))
        response=request(reader,"status",("room",1,1))
        self.assertTrue(response["ok"])
        reader.open_control_channel.assert_called_once()
        ch.close.assert_called_once()
        reader.close.assert_not_called()
        ch.exec_command.assert_called_once()

    def test_oem_call_is_allowlisted_and_not_retried(self):
        from types import SimpleNamespace
        import sys
        from mapping_service_bridge import run
        class Status:
            Request=Mock(return_value=object())
        class Control:
            Request=Mock(side_effect=lambda **kw:kw)
        node=Mock()
        status_client=Mock(wait_for_service=Mock(return_value=True))
        control_client=Mock(wait_for_service=Mock(return_value=True))
        status_future=Mock(done=Mock(return_value=True),
                           result=Mock(return_value=SimpleNamespace(module_status=0,app_id=0,
                                                                    progress=0.,error_info="")))
        status_client.call_async.return_value=status_future
        control_client.call_async.return_value=Mock(done=Mock(return_value=True),
                                                   result=Mock(return_value=SimpleNamespace(result=True)))
        node.create_client.side_effect=lambda typ, path: status_client if typ is Status else control_client
        ros=Mock(create_node=Mock(return_value=node))
        modules={"rclpy":ros, "nav_interfaces":SimpleNamespace(),
                 "nav_interfaces.srv":SimpleNamespace(MappingModuleStatus=Status,MappingControlService=Control)}
        with patch.dict(sys.modules,modules),patch("mapping_service_bridge.conflicts",return_value=[]):
            reply=run("/ns","start","room",1,1)
        self.assertTrue(reply["accepted"])
        control_client.call_async.assert_called_once_with({"command":1,"app_id":1,"map_id":1,"map_name":"room"})
        self.assertEqual([call.args[1] for call in node.create_client.call_args_list],
                         ["/ns/MappingModuleStatus","/ns/MappingControlService","/ns/MappingModuleStatus"])

    def test_connection_change_blocked_while_mapping_panel_open(self):
        from types import SimpleNamespace
        from kuka_joystick import App
        app=SimpleNamespace(mapping_dialog=Mock(window=Mock(winfo_exists=Mock(return_value=True))),
                            ros_status=Mock(),disconnect_ros=Mock())
        App.toggle_connection(app)
        app.disconnect_ros.assert_not_called()
        app.ros_status.set.assert_called_once()
