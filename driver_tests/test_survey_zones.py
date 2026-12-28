import unittest
import numpy as np
from auto_mapping import Raster
from survey_frontier import frontier_data
from survey_se2 import plan_se2,footprint,turn_mask
from survey_zones import rectangle,masks,Zone,MAX_ZONES


def raster(image):
    h,w=image.shape
    return Raster(w,h,.05,image.tobytes())


class SurveyZonesTests(unittest.TestCase):
    def test_priority_frontier_split_and_rank(self):
        image=np.full((90,125),128,np.uint8); image[5:85,5:120]=255
        model=raster(image); original=model.pixels
        p,f=masks(model,[rectangle('priority',(35,0),(75,6))])
        report=plan_se2(model,(50,45),priority=p,forbidden=f,rank_gain=True)
        self.assertTrue(report.candidates,report.status)
        c=report.candidates[0]
        self.assertTrue(c.priority)
        self.assertTrue(all(35<=x<=75 and y==5 for x,y in report.clusters[c.cluster]))
        self.assertGreater(c.gain_cells,0)
        self.assertEqual(model.pixels,original)

    def test_forbidden_barrier_and_footprint(self):
        image=np.full((80,120),128,np.uint8); image[5:75,5:115]=255
        model=raster(image); p,f=masks(model,[rectangle('forbidden',(58,0),(62,79))])
        report=plan_se2(model,(30,40),forbidden=f)
        self.assertTrue(report.candidates,report.status)
        free=(image==255)&~f
        for c in report.candidates:
            self.assertTrue(all(x<58 for x,y in c.path))
            for x,y,yaw in c.poses:
                self.assertTrue(footprint(free,.05,yaw)[y,x])
            for a,b in zip(c.poses,c.poses[1:]):
                if a[:2]==b[:2]:
                    delta=(b[2]-a[2]+np.pi)%(2*np.pi)-np.pi
                    self.assertTrue(turn_mask(free,.05,a[2],delta)[a[1],a[0]])

    def test_forbidden_unknown_not_frontier_or_gain(self):
        image=np.zeros((80,100),np.uint8)
        image[5:75,5:95]=255; image[0:5,5:95]=128
        model=raster(image)
        p,f=masks(model,[rectangle('priority',(0,0),(99,5)),rectangle('forbidden',(0,0),(99,4))])
        report=plan_se2(model,(40,40),priority=p,forbidden=f)
        self.assertFalse(report.clusters)
        self.assertFalse(report.candidates)
        self.assertEqual(model.pixels,image.tobytes())

    def test_forbid_footprint_not_just_robot_centre(self):
        image=np.full((80,100),128,np.uint8); image[5:75,5:95]=255
        model=raster(image)
        p,f=masks(model,[rectangle('forbidden',(46,40),(46,40))])
        self.assertFalse(f[40,40])
        r=plan_se2(model,(40,40),forbidden=f)
        self.assertFalse(r.candidates)
        self.assertIn('запрещённую',r.status)

    def test_overlap_and_validation(self):
        model=raster(np.full((20,30),128,np.uint8))
        p,f=masks(model,[rectangle('priority',(10,10),(0,0)),rectangle('forbidden',(5,5),(12,12))])
        self.assertTrue(p[0,0]); self.assertFalse(p[5,5]); self.assertTrue(f[5,5])
        with self.assertRaises(ValueError): masks(model,[Zone('priority',-1,0,2,2)])
        with self.assertRaises(ValueError): masks(model,[rectangle('priority',(0,0),(1,1))]*(MAX_ZONES+1))
        with self.assertRaises(ValueError): plan_se2(model,(1,1),forbidden=np.zeros((1,1),bool))
