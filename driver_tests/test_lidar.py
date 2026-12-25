import base64
import math
import os
import struct
import tempfile
import unittest
from unittest.mock import patch
import json

from lidar_bridge import snapshot
from lidar_protocol import (HEADER, decode_scan, points, raster_cells,
                            fresh, relative_pose, parse_record, PREFIX)

def fixture(n=2401, angle=-120.1, inc=.1):
    raw=bytearray(64096)
    struct.pack_into("<IIQ7fI",raw,48,0,0,1798187446223,
                     math.radians(angle),math.radians(angle+(n-1)*inc),
                     math.radians(inc),0,1/30,.05,50,n)
    struct.pack_into("<%df"%n,raw,96,*([1.,51.,float("nan")]+[2.]*(n-3)))
    struct.pack_into("<%df"%n,raw,32096,*([12.]*n))
    return bytes(raw)

class TestLidar(unittest.TestCase):
    def test_live_layout_front(self):
        with tempfile.TemporaryFile() as f:
            f.write(fixture()); f.flush()
            s=decode_scan(snapshot(f.fileno()))
        self.assertEqual(s.count,2401)
        self.assertEqual(s.stamp,1798187446223)
        self.assertEqual(len(list(s.valid())),2399)
        self.assertEqual(s.intensities[-1],12)
        self.assertAlmostEqual(math.degrees(s.amin),-120.1,places=3)

    def test_live_layout_rear(self):
        with tempfile.TemporaryFile() as f:
            f.write(fixture(2081,-104.1)); f.flush()
            s=decode_scan(snapshot(f.fileno()))
        self.assertEqual(s.count,2081)
        self.assertEqual(len(list(s.valid())),2079)

    def test_torn_or_short_frame(self):
        with patch("lidar_bridge.os.pread",side_effect=[fixture(), bytes(64096)]*3):
            self.assertIsNone(snapshot(3))
        with tempfile.TemporaryFile() as f:
            f.write(b"short");f.flush()
            self.assertIsNone(snapshot(f.fileno()))

    def test_invalid_length(self):
        with self.assertRaises(ValueError):
            decode_scan(base64.b64encode(b"bad").decode())

    def test_transform(self):
        with tempfile.TemporaryFile() as f:
            f.write(fixture(3,0));f.flush()
            s=decode_scan(snapshot(f.fileno()))
        self.assertAlmostEqual(next(points(s,"front"))[0],1.422)
        self.assertAlmostEqual(next(points(s,"rear"))[0],-1.410)
        self.assertEqual(raster_cells([(0.01,.01),(.049,.049),(-.01,-.01)]),{(0,0),(-1,-1)})
        x,y=relative_pose(1,2,{"x":1,"y":1,"yaw":math.pi/2})
        self.assertAlmostEqual(x,1)
        self.assertAlmostEqual(y,0)

    def test_envelope_and_freshness(self):
        with tempfile.TemporaryFile() as f:
            f.write(fixture());f.flush()
            b=snapshot(f.fileno())
        d={"schema":1,"wall_ms":1798187446273,"scans":{"front":b,"rear":None},"odom":None}
        obj, scans=parse_record(PREFIX+json.dumps(d).encode())
        self.assertTrue(fresh(scans["front"].stamp,obj["wall_ms"]))
        self.assertFalse(fresh(scans["front"].stamp,obj["wall_ms"]+600))
        self.assertIsNone(scans["rear"])
        with self.assertRaises(ValueError):
            parse_record(PREFIX+b'{"schema":1}')

if __name__=="__main__":
    unittest.main()
