import time
import unittest
from unittest.mock import patch
from mapping_preview import Grid, Preview
from nng_mapping import MappingReader
from live_exploration import capture_snapshot


def frame(pose=(4.05, 2.95, 0.), *, offset=(0.,0.), pixels=None, width=80, height=60):
    if pixels is None:
        p = bytearray([128])*(width*height)
        for y in range(5,height-5):
            p[y*width+5:y*width+width-5] = bytes([255])*(width-10)
        pixels = bytes(p)
    return Preview((1,2), pose, (), Grid(width,height,.1,offset,pixels))


class NativePreviewTests(unittest.TestCase):
    def test_projection_is_hypothesis_and_plan_is_raster_only(self):
        s = capture_snapshot((1,10,frame()),11)
        self.assertEqual(s.projected_pose(),(40,30))
        p = s.plan(s.projected_pose())
        self.assertGreater(len(p.path),1)
        self.assertTrue(all(s.grid.pixels[y*s.grid.width+x]==255 for x,y in p.path))
        self.assertEqual(p.path[0],(40,30))

    def test_offset_and_boundary(self):
        s = capture_snapshot((1,10,frame((2.05,-1.05,0),offset=(2.,-7.))),10)
        self.assertEqual(s.projected_pose(),(0,0))
        s = capture_snapshot((1,10,frame((-0.01,2.,0))),10)
        self.assertIsNone(s.projected_pose())
        s = capture_snapshot((1,10,frame(None)),10)
        self.assertIsNone(s.projected_pose())
        self.assertTrue(s.plan((40,30)).path)

    def test_reject_unsupported_and_stale(self):
        for rec,now in [(None,10),((1,10,frame()),14),((1,10,frame()),9),
                        ((1,10,frame(pixels=b"PNG")),10),
                        ((1,10,frame(pixels=bytes([254])*4800)),10),
                        ((1,10,Preview((1,0),(0,0,0),((1,1),),None)),10)]:
            with self.subTest(now=now):
                with self.assertRaises(ValueError):
                    capture_snapshot(rec,now)

    def test_wire_grid_and_pose_from_same_envelope(self):
        import struct
        from mapping_preview import PREFIX
        def varint(n):
            data=bytearray()
            while n>=128:
                data.append((n&127)|128)
                n >>= 7
            data.append(n)
            return bytes(data)
        def record(field,payload):
            return varint(field*8+2)+varint(len(payload))+payload
        def f(field,value):
            return varint(field*8+5)+struct.pack("<f",value)
        g=frame().grid
        grid=b"\x08"+varint(g.height)+b"\x10"+varint(g.width)+f(4,g.resolution)+record(5,g.pixels)
        pose=record(1,f(1,4.05)+f(2,2.95))
        raw=PREFIX+record(2,grid)+record(3,pose)
        reader=MappingReader("robot")
        reader._record(raw)
        s=capture_snapshot(reader.grid_preview(),time.monotonic())
        self.assertEqual(s.grid.pixels,g.pixels)
        self.assertEqual(s.projected_pose(),(40,30))
        self.assertTrue(s.plan((40,30)).path)

    def test_reader_never_joins_grid_and_newer_pose(self):
        reader = MappingReader("robot")
        a=frame()
        b=Preview((2,0),(1,1,1),((1,1),),None)
        with patch("nng_mapping.decode_preview",side_effect=[a,b]):
            reader._record(b"grid")
            reader._record(b"points")
        self.assertIs(reader.grid_preview()[2],a)
        self.assertIs(reader.preview()[2],b)
        self.assertEqual(reader.grid_preview()[0],1)
        reader.close()
        self.assertIsNone(reader.grid_preview())

    def test_reader_clears_old_grid_on_gap(self):
        reader=MappingReader("robot")
        with patch("nng_mapping.decode_preview",side_effect=[frame(),None]), patch("nng_mapping.time.monotonic",side_effect=[10,20]):
            reader._record(b"grid")
            reader._record(b"bad")
        self.assertIsNone(reader.grid_preview())
