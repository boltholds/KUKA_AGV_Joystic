import math
import struct
import unittest
from mapping_preview import PREFIX, decode_preview, preview_ppm
from map_view import Viewport
from nng_mapping import MappingReader


def record(tag, payload):
    assert len(payload) < 128
    return bytes([tag * 8 + 2, len(payload)]) + payload


def floating(tag, value):
    return bytes([tag * 8 + 5]) + struct.pack("<f", value)


def sample(x=1.5, y=-2.):
    return (PREFIX + record(1, b"\x08\x01\x10\x02") +
            record(2, b"\x1a\x00") +
            record(3, record(1, b"") + floating(2, -math.pi/4)) +
            record(4, floating(1, x) + floating(2, y)) +
            record(4, floating(2, 1.)))


class PreviewTests(unittest.TestCase):
    def test_observed_envelope(self):
        p = decode_preview(sample())
        self.assertEqual(p.stamp, (1, 2))
        self.assertEqual(p.points, ((1.5, -2.), (0.,1.)))
        self.assertAlmostEqual(p.pose_hint[2], -math.pi/4)

    def test_reject_invalid_payloads(self):
        for data in (b"", b"protobuf/map_raw", sample()[:-1], sample()+b"\x00",
                     sample(float("nan")), sample(float("inf")), sample(10001)):
            with self.subTest(data=data[:30]):
                self.assertIsNone(decode_preview(data))

    def test_decode_does_not_replace_valid_preview_with_unknown_message(self):
        reader = MappingReader("robot")
        reader._record(sample())
        first = reader.preview()
        reader._record(b"unrecognized")
        self.assertEqual(reader.preview(), first)
        self.assertEqual(reader.status()["decoded_frames"],1)
        self.assertEqual(reader.status()["frames"],2)

    def test_raster_is_centered_in_view(self):
        view = Viewport((0.,0.,0.), 20, 20, 5.)
        ppm = preview_ppm(((0.,0.),(1.,0.)),view)
        header=b"P6\n20 20\n255\n"
        self.assertTrue(ppm.startswith(header))
        pixels=ppm[len(header):]
        self.assertEqual(len(pixels),20*20*3)
        def pixel(x,y):
            i=(y*20+x)*3
            return pixels[i:i+3]
        self.assertEqual(pixel(10,10),b"\x65\xd6\xb1")
        self.assertEqual(pixel(10,5),b"\x65\xd6\xb1")
        self.assertEqual(pixel(0,0),b"\x11\x1e\x29")
