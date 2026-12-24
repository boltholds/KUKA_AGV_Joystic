import json
from pathlib import Path
import tempfile
import threading
import time
from types import SimpleNamespace
import unittest
from unittest.mock import patch, Mock
import zipfile

from nng_mapping import MappingReader, write_capture
import nng_mapping


class MappingReaderTests(unittest.TestCase):
    def test_receive_and_close(self):
        class Timeout(Exception):
            pass

        got_frame = threading.Event()
        class Sub:
            def __init__(self, **kwargs):
                self.kwargs = kwargs
                self.subscribe = Mock()
                self.dial = Mock()
                self.first = True
                self.closed = False
            def __enter__(self):
                return self
            def __exit__(self, *args):
                self.closed = True
            def recv(self):
                if self.first:
                    self.first = False
                    return b"\x00\xffsample"
                got_frame.set()
                time.sleep(.005)
                raise Timeout()

        sub = Sub()
        with patch.dict("sys.modules", {"pynng": SimpleNamespace(Sub0=Mock(return_value=sub), Timeout=Timeout)}):
            reader = MappingReader("192.168.1.208")
            reader.start()
            try:
                self.assertTrue(got_frame.wait(2))
                self.assertEqual(reader.status()["frames"], 1)
                self.assertEqual(reader.samples()[0][2], b"\x00\xffsample")
                sub.subscribe.assert_called_once_with(b"")
                sub.dial.assert_called_once_with("tcp://192.168.1.208:5573", block=False)
            finally:
                reader.close()
                reader._thread.join(2)
            self.assertFalse(reader._thread.is_alive())
            self.assertTrue(sub.closed)
            self.assertEqual(reader.status()["state"], "Disconnected")

    def test_capture_is_bounded_and_stale(self):
        reader = MappingReader("robot.local")
        with patch.multiple(nng_mapping, MAX_FRAME=8, MAX_CAPTURE=12, MAX_SAMPLES=3):
            for i in range(10):
                reader._record(bytes([i])*5)
            reader._record(b"123456789")
        status = reader.status(time.monotonic()+4)
        self.assertEqual(status["frames"], 10)
        self.assertEqual(status["saved"], 2)
        self.assertEqual(status["saved_bytes"], 10)
        self.assertEqual(status["state"], "Waiting for new frames")
        self.assertEqual([x[0] for x in reader.samples()], [9,10])

    def test_archive_preserves_binary_and_boundaries(self):
        reader = MappingReader("robot")
        reader._record(b"\x00\xff")
        reader._record(b"abc")
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)/"capture.zip"
            write_capture(path,reader.address,reader.samples())
            with zipfile.ZipFile(path) as archive:
                manifest = json.loads(archive.read("manifest.json"))
                self.assertEqual(manifest["format"],"unknown")
                self.assertEqual(manifest["endpoint"],reader.address)
                self.assertEqual([archive.read(f["file"]) for f in manifest["frames"]], [b"\x00\xff",b"abc"])

    def test_invalid_host(self):
        with self.assertRaises(ValueError):
            MappingReader("tcp://robot:5573")

    def test_missing_dependency(self):
        reader = MappingReader("robot")
        with patch.dict("sys.modules", {"pynng": None}):
            reader.start()
            reader._thread.join(2)
        self.assertIn("pynng unavailable",reader.status()["state"])
