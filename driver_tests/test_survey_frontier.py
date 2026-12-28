import unittest
import numpy as np
from auto_mapping import Raster
from guided_mapping import footprint_mask
from survey_frontier import plan, frozen_raster


def model(image):
    h,w=image.shape
    return Raster(w,h,.05,image.astype(np.uint8).tobytes())


class SurveyFrontierTests(unittest.TestCase):
    def test_cluster_and_route_inside_full_footprint(self):
        image=np.full((90,125),128,np.uint8); image[5:85,5:90]=255
        image[38:52,40:44]=0
        m=model(image); report=plan(m,(24,45))
        self.assertTrue(report.clusters); self.assertTrue(report.candidates)
        mask,r=footprint_mask(m,np.ones_like(image,dtype=bool),np.zeros_like(image,dtype=bool))
        self.assertEqual(report.radius_cells,r)
        for c in report.candidates:
            self.assertEqual(c.path[0],(24,45)); self.assertEqual(c.path[-1],c.goal)
            self.assertTrue(all(mask[y,x] for x,y in c.path))
            self.assertTrue(all(abs(a[0]-b[0])+abs(a[1]-b[1])==1 for a,b in zip(c.path,c.path[1:])))

    def test_narrow_corridor_and_unknown_start(self):
        image=np.full((100,100),128,np.uint8); image[45:55,5:95]=255
        report=plan(model(image),(20,50)); self.assertTrue(report.clusters); self.assertFalse(report.candidates)
        image[10:80,10:80]=255; image[44:46,44:46]=128
        self.assertFalse(plan(model(image),(45,45)).candidates)

    def test_unreachable_frontier_not_selected(self):
        image=np.zeros((100,170),np.uint8)
        image[5:95,5:72]=255; image[5:95,90:165]=255
        image[0:5,5:72]=128; image[0:5,90:165]=128
        r=plan(model(image),(32,50)); self.assertGreaterEqual(len(r.clusters),2)
        self.assertTrue(r.candidates)
        self.assertTrue(all(c.goal[0]<72 and all(x<72 for x,y in c.path) for c in r.candidates))

    def test_frozen_pose_transform_and_padding(self):
        m,origin,start=frozen_raster({'occupancy':((-2,-1,255),(-1,1,0)), 'slam_trail':((-.075,-.025,0),)})
        self.assertEqual((m.width,m.height),(4,5)); self.assertEqual(start,(1,3))
        np.testing.assert_allclose(origin,(-.15,-.1))
        self.assertEqual(m.pixels[start[1]*m.width+start[0]],255)
        self.assertEqual(m.pixels[0],128)

    def test_raster_size_limit(self):
        with self.assertRaises(ValueError):
            frozen_raster({'occupancy':((0,0,255),(600,600,0))})
