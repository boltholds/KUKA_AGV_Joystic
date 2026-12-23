import json
import tempfile
import unittest
from pathlib import Path
from zipfile import ZipFile

from mapping_preview import Preview, Grid
from online_mapping import OnlineMap, frontier_mask, raster_metrics, save_diagnostic


def frame(points=((1.,2.),), pose=(0.,0.,0.), grid=None, stamp=(1,0)):
    return Preview(stamp,pose,points,grid)


class OnlineMapTests(unittest.TestCase):
    def setUp(self):
        self.model = OnlineMap()
        self.source = object()

    def update(self, seq, f, now=10, grid=None):
        self.model.update(self.source,(seq,now,f),grid,now)

    def test_points_never_generate_raster(self):
        self.update(1,frame())
        self.assertIsNone(self.model.snapshot)
        self.assertEqual(self.model.cloud.points,((1.,2.),))

    def test_stationary_accumulation_and_movement_reset(self):
        self.update(1,frame())
        self.update(2,frame(((3.,4.),)))
        self.assertEqual(len(self.model.accumulated()),2)
        self.update(3,frame(((5.,6.),),pose=(.006,0.,0.)))
        self.assertEqual(self.model.accumulated(),((5.,6.),))

    def test_anchor_not_previous_pose(self):
        self.update(1,frame())
        self.update(2,frame(((3.,4.),),pose=(.004,0.,0.)))
        self.update(3,frame(((5.,6.),),pose=(.008,0.,0.)))
        self.assertEqual(self.model.accumulated(),((5.,6.),))

    def test_stale_clears_and_source_change(self):
        f=frame()
        self.update(1,f)
        self.model.update(self.source,(1,10,f),None,14)
        self.assertIsNone(self.model.cloud)
        self.assertEqual(self.model.accumulated(),())
        self.update(2,f,15)
        self.model.update(object(),(1,16,frame(((9.,9.),))),None,16)
        self.assertEqual(self.model.accumulated(),((9.,9.),))

    def test_backwards_stamp_resets(self):
        self.update(1,frame(stamp=(20,0)))
        self.update(2,frame(((3.,4.),),stamp=(1,0)))
        self.assertEqual(self.model.accumulated(),((3.,4.),))

    def test_independent_raster_sequence_and_staleness(self):
        g=Grid(3,3,.05,(0.,0.),bytes([0,255,128,255,254,255,0,0,0]))
        r=(2,9,frame(grid=g))
        self.update(3,frame(),grid=r)
        self.assertEqual(self.model.snapshot.sequence,2)
        self.assertEqual(self.model.cloud.sequence,3)
        self.update(4,frame(),now=13,grid=r)
        self.assertIsNone(self.model.snapshot)

    def test_new_native_raster_replaces_not_merges(self):
        a=Grid(2,2,.05,(0.,0.),bytes([255,0,128,255]))
        b=Grid(3,2,.05,(1.,0.),bytes([128,255,255,128,128,0]))
        self.update(1,frame(grid=a),grid=(1,10,frame(grid=a)))
        self.update(2,frame(grid=b),now=11,grid=(2,11,frame(grid=b)))
        self.assertEqual(self.model.snapshot.sequence,2)
        self.assertEqual(self.model.snapshot.grid,b)

    def test_view_large_grid_not_plannable(self):
        g=Grid(600,600,.05,(0.,0.),bytes([255])*360000)
        self.update(1,frame(grid=g),grid=(1,10,frame(grid=g)))
        self.assertEqual(self.model.snapshot.grid,g)
        with self.assertRaises(ValueError):
            self.model.snapshot.plan((100,100))

    def test_frontier_mask_no_wrap_and_intermediate_unknown(self):
        g=Grid(3,2,.1,(0.,0.),bytes([0,0,255,128,255,254]))
        self.assertEqual(frontier_mask(g).tolist(),[[False,False,True],[False,True,False]])
        free,occ,unknown=raster_metrics(g)
        self.assertAlmostEqual(free,.02)
        self.assertAlmostEqual(occ,.02)
        self.assertAlmostEqual(unknown,100/3)
        g=Grid(3,2,.1,(0.,0.),bytes([0,0,255,128,0,0]))
        self.assertFalse(frontier_mask(g).any())

    def test_export_preserves_original_and_distinct_provenance(self):
        g=Grid(2,2,.05,(1.,2.),bytes([0,128,254,255]))
        self.update(3,frame(),grid=(2,9,frame(grid=g)))
        with tempfile.TemporaryDirectory() as d:
            p=Path(d)/"diagnostic.zip"
            save_diagnostic(p,self.model.snapshot,self.model.cloud,"test")
            with ZipFile(p) as z:
                m=json.loads(z.read("diagnostic.json"))
                self.assertFalse(m["registered"])
                self.assertFalse(m["navigation_enabled"])
                self.assertEqual(m["native_grid"]["sequence"],2)
                self.assertEqual(m["cloud"]["sequence"],3)
                self.assertEqual(z.read("native_preview.pgm"),b"P5\n2 2\n255\n"+g.pixels)
                self.assertIn(b"1.0,2.0",z.read("cloud.csv"))

    def test_no_pose_no_accumulation(self):
        self.update(1,frame())
        self.update(2,frame(pose=None))
        self.assertEqual(self.model.accumulated(),())
        self.assertEqual(self.model.cloud.trace,())

    def test_same_frame_not_added_again(self):
        self.update(1,frame())
        self.update(1,frame(((3.,4.),)))
        self.assertEqual(self.model.accumulated(),((1.,2.),))
