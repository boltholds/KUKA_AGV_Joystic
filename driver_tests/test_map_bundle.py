import io
import tarfile
import tempfile
import unittest
from pathlib import Path
import numpy as np
from map_bundle import load_bundle, parse_graph, pixel_cell, pixel_xy, match_points, nng_translation_hypothesis
from mapping_preview import Preview, Grid
from live_exploration import capture_snapshot

YAML=b"image: /opt/robot/map/lab.pgm\nresolution: 0.1\norigin: [0,0,0]\n"
PIXELS=bytes([0,128,255,170,255,0,128,255,255])
GRAPH=b"VERTEX2 0 0.15 0.15 0\nROBOTLASER71 0 0 1 .1 50 .01 0 2 .1 50 2 3 4 .05 .15 0 .15 .15 0 0 0 1798040973 rosbag 1798040973\n#SEQUENTIAL EDGES\n#LOOP EDGES\n"
FILES={"lab.yaml":YAML,"lab.pgm":b"P5\n3 3\n255\n"+PIXELS,"lab.bin":GRAPH,"lab.xml":b"<FeatureMap><Reflector/></FeatureMap>"}


def archive(path,files):
    with tarfile.open(path,"w:gz") as t:
        for name,data in files.items():
            f=tarfile.TarInfo(name);f.size=len(data);t.addfile(f,io.BytesIO(data))


class MapBundleTests(unittest.TestCase):
    def load(self,files=FILES):
        with tempfile.TemporaryDirectory() as d:
            p=Path(d)/"map.tar.gz";archive(p,files);return load_bundle(p)

    def test_graph_and_gray(self):
        b=self.load()
        self.assertEqual(b.histogram(),{0:2,128:2,255:4,"other":1})
        self.assertEqual(len(b.vertices),1)
        self.assertEqual(len(b.scans),1)
        s=b.scans[0]
        self.assertEqual(s.sensor_id,71)
        self.assertEqual(s.stamp,1798040973)
        self.assertEqual(s.intensities,(3.,4.))
        np.testing.assert_allclose(s.endpoints(),[[.15,.15]])
        self.assertEqual(pixel_cell(b.raster,b.vertices[0].pose[:2]),(1,1))
        self.assertEqual(b.raster.pixels,PIXELS)

    def test_bad_bin_is_reported_without_using_graph(self):
        b=self.load({**FILES,"lab.bin":b"VERTEX2 0 nan 1 0"})
        self.assertFalse(b.vertices)
        self.assertTrue(any("BIN не разобран" in n for n in b.notes))

    def test_path_escape_rejected(self):
        with self.assertRaises(ValueError):self.load({**FILES,"../lab.json":b"{}"})

    def test_missing_pgm_rejected(self):
        with self.assertRaises(ValueError):self.load({"lab.yaml":YAML})

    def test_match_excludes_outside(self):
        r=self.load().raster
        m=match_points(r,[(.05,.25),(.25,.15),(.15,.15),(-1,0)],.15)
        self.assertEqual((m.total,m.in_map,m.matched),(4,3,3))

    def test_nng_hypothesis_translation(self):
        v=self.load().vertices[0]
        f=Preview((1,2),(1,2,0),((1,2),(2,2)))
        np.testing.assert_allclose(nng_translation_hypothesis(f,v),[[.15,.15],[1.15,.15]])

    def test_snapshot_grayscale_unknown(self):
        p=bytearray([255])*1600;p[0]=170;p[1]=128
        frame=Preview((1,2),(2,2,0),(),Grid(40,40,.1,(0,0),bytes(p)))
        snap=capture_snapshot((1,10,frame),10)
        self.assertEqual(snap.grid.pixels[0],170)
        self.assertAlmostEqual(snap.plan((20,20)).observed_percent,1598/16)

    def test_invalid_scan_count(self):
        with self.assertRaises(ValueError):parse_graph(GRAPH.replace(b" 2 .1 50 ",b" 99999 .1 50 "))
