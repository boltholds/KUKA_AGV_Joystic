import math
import unittest
import numpy as np
from survey_geometry import geometry
from survey_frontier import plan, supported_boundary
from auto_mapping import Raster


def as_raster(image):
    h,w=image.shape
    return Raster(w,h,.05,image.tobytes())


class GeometryTests(unittest.TestCase):
    def test_body_rotation_and_no_raster_mutation(self):
        image=np.full((80,80),128,np.uint8); image[40,40]=0
        before=image.copy()
        g=geometry(image,(-2.,-2.),.05,(0.,0.,0.))
        self.assertAlmostEqual(max(x for x,y in g.corners)-min(x for x,y in g.corners),.980/.05)
        self.assertAlmostEqual(max(y for x,y in g.corners)-min(y for x,y in g.corners),.650/.05)
        self.assertEqual(g.occupied,1); self.assertGreater(len(g.unknown),0)
        rot=geometry(image,(-2.,-2.),.05,(0.,0.,math.pi/2))
        self.assertAlmostEqual(max(y for x,y in rot.corners)-min(y for x,y in rot.corners),.980/.05)
        self.assertLess(rot.heading[1],rot.centre[1])
        self.assertLess(dict(rot.sensors)['front'][1],rot.centre[1])
        np.testing.assert_array_equal(image,before)

    def test_thin_ray_rejected_without_erasing_cells(self):
        image=np.full((90,125),128,np.uint8); image[15:75,5:65]=255; image[44,65:120]=255
        original=image.copy(); report=plan(as_raster(image),(30,45))
        self.assertGreater(report.thin_rejected,40)
        self.assertTrue(report.clusters)
        self.assertTrue(all(x<70 for group in report.clusters for x,y in group))
        np.testing.assert_array_equal(image,original)
        free=np.eye(30,dtype=bool); support,n=supported_boundary(free,np.ones_like(free),.05)
        self.assertFalse(support.any()); self.assertEqual(n,30)

    def test_replan_when_new_obstacle_blocks_start(self):
        image=np.full((90,125),128,np.uint8); image[5:85,5:90]=255
        start=(30,45)
        first=plan(as_raster(image),start); self.assertTrue(first.candidates)
        image[45,31]=0
        second=plan(as_raster(image),start); self.assertFalse(second.candidates)
        self.assertIn('Старт',second.status)
