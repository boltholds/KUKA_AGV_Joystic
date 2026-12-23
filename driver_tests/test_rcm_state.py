import struct
import threading
import time
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import rcm_state
from rcm_state import RCMReader, PREFIX, decode_state
from rcm_state_panel import report_text


def var(v):
    out = bytearray()
    while v >= 128:
        out.append((v & 127) | 128)
        v >>= 7
    out.append(v)
    return bytes(out)


def integer(f, v):
    return var(f << 3) + var(v)


def blob(f, data):
    return var(f << 3 | 2) + var(len(data)) + data


def floating(f, x):
    return var(f << 3 | 5) + struct.pack("<f", x)


def packet():
    stamp = integer(1, 123) + integer(2, 34)
    mapping = integer(1, 1) + integer(2, 30) + blob(5, b"Lab")
    point = floating(1, 1.5) + floating(2, -2.)
    pose = blob(1, point) + floating(2, .5)
    loc = blob(1, pose) + integer(2, 2) + blob(3, point) + integer(5, 16)
    return PREFIX + blob(1, stamp) + blob(4, mapping) + blob(5, loc) + blob(9, point) + blob(19, b"fault")


class DecoderTests(unittest.TestCase):
    def test_state(self):
        r = decode_state(packet())
        self.assertEqual(r["timestamp"], (123, 34))
        self.assertEqual(r["mapping"]["status"], 1)
        self.assertEqual(r["mapping"]["progress_raw"], 30)
        self.assertEqual(r["mapping"]["map_name"], "Lab")
        self.assertEqual(r["localizer"]["pose"], (1.5, -2., .5))
        self.assertEqual(r["localizer"]["pose_quality"], 2)
        self.assertEqual(r["front_lidar_count"], 1)
        self.assertEqual(r["app_errors"], ("fault",))
        self.assertIn("Недостоверная", report_text(r))

    def test_absence_vs_proto_default(self):
        r = decode_state(PREFIX + blob(1, b"") + blob(4, b""))
        self.assertIsNone(r["localizer"])
        self.assertEqual(r["mapping"]["status"], 0)
        self.assertIn("LocalizerStatus отсутствует", report_text(r))

    def test_reject_invalid(self):
        for frame in (packet()[1:], packet()[:-1], PREFIX, PREFIX + integer(4, 1),
                      PREFIX + blob(4, b"") * 2, PREFIX + blob(4, blob(5, b"\xff")),
                      PREFIX + blob(5, blob(1, blob(1, floating(1, float("nan"))))),
                      PREFIX + blob(1, integer(2, 1000000000))):
            self.assertIsNone(decode_state(frame))

    def test_bounds_and_staleness(self):
        r = RCMReader("robot.local")
        r._record(packet())
        self.assertIsNotNone(r.snapshot()["report"])
        r._record(b"bad")
        self.assertEqual(r.snapshot()["decoded"], 1)
        self.assertIsNone(r.snapshot(time.monotonic() + 4)["report"])
        with patch.multiple(rcm_state, MAX_CAPTURE=12, MAX_SAMPLES=3, MAX_FRAME=8):
            for i in range(10):
                r._record(bytes([i]) * 5)
            r._record(b"x" * 9)
        self.assertEqual(len(r.samples()), 2)
        r.close()
        self.assertIsNone(r.snapshot()["report"])

    def test_sub_only(self):
        class Timeout(Exception):
            pass
        event = threading.Event()
        sub = Mock()
        sub.__enter__ = Mock(return_value=sub)
        sub.__exit__ = Mock()
        def recv():
            if not event.is_set():
                event.set()
                return packet()
            time.sleep(.005)
            raise Timeout()
        sub.recv.side_effect = recv
        module = SimpleNamespace(Sub0=Mock(return_value=sub), Timeout=Timeout)
        with patch.dict("sys.modules", {"pynng": module}):
            r = RCMReader("robot.local")
            r.start()
            try:
                self.assertTrue(event.wait(2))
                deadline = time.monotonic()+2
                while not r.snapshot()["decoded"] and time.monotonic() < deadline:
                    time.sleep(.005)
                self.assertEqual(r.snapshot()["decoded"], 1)
                sub.subscribe.assert_called_once_with(b"")
                sub.dial.assert_called_once_with("tcp://robot.local:5571", block=False)
                sub.send.assert_not_called()
            finally:
                r.close()
                r._thread.join(2)
            self.assertFalse(r._thread.is_alive())
