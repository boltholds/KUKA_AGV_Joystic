import json
import math
from pathlib import Path
import tempfile
import unittest
from mapping_preview import PREFIX, decode_preview, grayscale_ppm
from nng_mapping import MappingReader
from saved_map import SavedMap, read_pgm, reference_geometry
from test_mapping_preview import record, floating, sample

def grid_sample(pixels=b"\x00\x80\xff\x80"):
    return PREFIX + record(1,b"\x08\x01") + record(2,
        b"\x08\x02\x10\x02" + record(3,floating(1,1.)) +
        floating(4,.05)+record(5,pixels)) + b"\x28\x01"

class SavedMappingTests(unittest.TestCase):
    def test_grid_only(self):
        p=decode_preview(grid_sample())
        self.assertTrue(p.global_map)
        self.assertEqual(p.grid.width,2)
        self.assertEqual(p.grid.offset,(1.,0.))
        self.assertTrue(p.grid.raster_ready)
        self.assertIsNone(p.pose_hint)
        self.assertEqual(p.grid.pixels,b"\x00\x80\xff\x80")
        self.assertFalse(decode_preview(grid_sample(b"bad")).grid.raster_ready)

    def test_grid_retained_beyond_recent_frames(self):
        reader=MappingReader("robot")
        reader._record(grid_sample())
        for _ in range(20): reader._record(sample())
        self.assertEqual(reader.status()["grid_frames"],1)
        self.assertEqual(reader.samples()[0][0],1)
        self.assertEqual(len(reader.samples()),11)

    def test_accumulation_reset(self):
        reader=MappingReader("robot")
        reader._record(sample(1.,2.))
        reader._record(sample(3.,4.))
        self.assertEqual(len(reader.preview(True)[2].points),3)
        changed=sample(6.,7.).replace(floating(2,-3.141592653589793/4),floating(2,0.5),1)
        reader._record(changed)
        self.assertEqual(len(reader.preview(True)[2].points),2)
        reader.reset_accumulation()
        self.assertEqual(reader.status()["accumulated_points"],0)

    def test_saved_map(self):
        with tempfile.TemporaryDirectory() as d:
            root=Path(d)
            (root/"room.pgm").write_bytes(b"P5\n# test\n2 2\n255\n"+bytes([32,128,0,255]))
            yaml=root/"room.yaml"
            yaml.write_text("%YAML:1.0\nimage: /opt/robot/map/room.pgm\nresolution: 0.05\norigin: [0.0, 0.0, 0.0]\nnegate: 0\n")
            m=SavedMap.load(yaml)
            self.assertEqual(m.pixels,bytes([32,128,0,255]))
            self.assertAlmostEqual(m.coordinates(0,0)[1],.075)
            draft=m.draft([(0,0)])
            self.assertFalse(draft["registered"])
            self.assertNotIn("ros_map_id",draft)
            self.assertEqual(draft["waypoints"][0]["pixel_value"],32)
            with self.assertRaises(ValueError): m.coordinates(2,0)
            (root/"room.pgm").write_bytes(b"P5\n2 2\n255\n\x00")
            with self.assertRaises(ValueError): SavedMap.load(yaml)

    def test_manual_reference_is_metric_at_resize_and_rotation(self):
        m=SavedMap("lab",310,316,.05,(0.,0.,0.),bytes(310*316))
        for geom in ((10.,20.,620.,632.),(30.,40.,310.,316.),(25.,15.,930.,947.)):
            sx=geom[2]/(310*.05)
            sy=geom[3]/(316*.05)
            for yaw in (0,15,90,180):
                corners,center,front=reference_geometry(m,geom,100,150,yaw)
                def dist(a,b): return math.hypot((a[0]-b[0])/sx,(a[1]-b[1])/sy)
                self.assertAlmostEqual(dist(corners[0],corners[1]),.65)
                self.assertAlmostEqual(dist(corners[1],corners[2]),.98)
                self.assertAlmostEqual(dist(center,front),.49)
                self.assertAlmostEqual((corners[0][0]+corners[2][0])/2,center[0])
                self.assertAlmostEqual((corners[0][1]+corners[2][1])/2,center[1])
            self.assertLess(reference_geometry(m,geom,100,150,0)[2][1],
                            reference_geometry(m,geom,100,150,0)[1][1])
        self.assertNotIn("reference",m.draft([(1,1)]))

    def test_raster_order(self):
        ppm,w,h=grayscale_ppm(bytes([0,128,255,42]),2,2,2,2)
        self.assertEqual((w,h),(2,2))
        self.assertTrue(ppm.endswith(bytes([0,128,255,42])))
