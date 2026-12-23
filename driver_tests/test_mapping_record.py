import json
import sys
import tempfile
import types
import unittest
import zipfile
from pathlib import Path
from unittest.mock import patch

from record_mapping import bridge_source, capture, frame_metadata
from mapping_record_bridge import PREFIX


class Channel:
    def __init__(self):
        self.payload = b"".join((PREFIX + json.dumps(obj) + "\n").encode() for obj in (
            {"type": "ready", "namespace": "/test", "robot_wall_ns": 10},
            {"type": "sample", "topic": "odom_raw", "data": {"x": 1}},
            {"type": "done", "counts": {"odom_raw": 1}},
        ))
    def exec_command(self, command):
        self.command = command
    def recv_ready(self):
        return bool(self.payload)
    def recv(self, _):
        data, self.payload = self.payload, b""
        return data
    def recv_stderr_ready(self):
        return False
    def exit_status_ready(self):
        return not self.payload
    def close(self):
        pass


class Sub:
    def __init__(self, **kwargs):
        self.kwargs = kwargs
    def __enter__(self):
        return self
    def __exit__(self, *args):
        pass
    def subscribe(self, topic):
        pass
    def dial(self, endpoint, block):
        pass
    def recv(self):
        return b"unknown frame"


class TestRecorder(unittest.TestCase):
    def test_bridge_compiles_and_serializer_available(self):
        env = {"__name__": "not_main"}
        exec(compile(bridge_source(), "<bridge>", "exec"), env)
        self.assertEqual(env["message_to_json"]([1, float("nan")]), [1, None])

    def test_unrecognized_frame_preserved(self):
        meta = frame_metadata(b"raw", 1, 1000000000, 20)
        self.assertFalse(meta["decoded"])
        self.assertEqual(meta["pc_monotonic_ns"], 20)

    def test_capture_preserves_ros_and_nng(self):
        channel = Channel()
        client = types.SimpleNamespace(get_transport=lambda: types.SimpleNamespace(
            open_session=lambda **kw: channel))
        fake = types.SimpleNamespace(Sub0=Sub, Timeout=TimeoutError)
        with tempfile.TemporaryDirectory() as tmp, patch.dict(sys.modules, {"pynng": fake}):
            output = Path(tmp) / "capture.zip"
            result = capture(client, "/test", "tcp://localhost:5573", 1, output)
            self.assertTrue(result["ros_finished"])
            self.assertEqual(result["ros_counts"], {"odom_raw": 1})
            with zipfile.ZipFile(output) as archive:
                self.assertEqual(archive.read("frame_00000001.bin"), b"unknown frame")
                records = [json.loads(row) for row in archive.read("ros.jsonl").splitlines()]
                self.assertEqual(records[1]["data"], {"x": 1})
                self.assertIn("pc_monotonic_ns", records[1])
                self.assertEqual(json.loads(archive.read("manifest.json"))["raster_frames"], 0)
