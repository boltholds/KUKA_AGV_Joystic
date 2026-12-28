import math
import unittest
import numpy as np
from auto_mapping import Raster
from survey_frontier import plan
from survey_se2 import plan_se2, footprint, turn_mask, ANGLE, DIRECTIONS


def raster(image):
    h,w=image.shape
    return Raster(w,h,.05,image.tobytes())


class SE2Tests(unittest.TestCase):
    def test_corridor_only_longitudinal(self):
        image=np.full((60,100),128,np.uint8)
        image[20:40,5:95]=255
        model=raster(image); start=(30,30)
        self.assertFalse(plan(model,start).candidates)
        report=plan_se2(model,start,0)
        self.assertTrue(report.candidates,report.status)
        self.assertFalse(plan_se2(model,start,math.pi/2).candidates)
        for candidate in report.candidates:
            self.assertEqual(candidate.poses[0],(*start,0.))
            self.assertTrue(all(y==30 and yaw==0 for x,y,yaw in candidate.poses))
        self.assertFalse(turn_mask(image==255,.05,0,ANGLE)[30,30])

    def test_path_primitives_and_sweeps(self):
        image=np.full((80,100),128,np.uint8)
        image[5:75,5:95]=255; image[35:48,48:55]=0
        start=(25,35); yaw=.17
        report=plan_se2(raster(image),start,yaw)
        self.assertTrue(report.candidates,report.status)
        free=image==255; saw_turn=False
        for candidate in report.candidates:
            self.assertEqual(candidate.poses[0],(*start,yaw))
            for a,b in zip(candidate.poses,candidate.poses[1:]):
                x,y,t=a; u,v,z=b
                if (x,y)==(u,v):
                    saw_turn=True
                    delta=(z-t+math.pi)%math.tau-math.pi
                    self.assertLessEqual(abs(delta),ANGLE+1e-8)
                    for k in range(13):
                        self.assertTrue(footprint(free,.05,t+delta*k/12)[y,x])
                else:
                    self.assertEqual(t,z)
                    dx,dy=DIRECTIONS[round(t/ANGLE)%8]
                    self.assertIn((u-x,v-y),((dx,dy),(-dx,-dy)))
                self.assertTrue(footprint(free,.05,z)[v,u])
        self.assertTrue(saw_turn)

    def test_unknown_start_and_map_edge(self):
        image=np.full((70,70),128,np.uint8); image[3:67,3:67]=255
        image[35,35]=128; original=image.copy()
        self.assertIn('Старт',plan_se2(raster(image),(35,35)).status)
        self.assertFalse(plan_se2(raster(image),(3,3)).candidates)
        np.testing.assert_array_equal(image,original)

    def test_rotation_checks_intermediate_angles(self):
        free=np.ones((61,61),bool); center=30
        # Find a cell intersecting the intermediate conservative footprint
        # but not either endpoint footprint.
        found=False
        for dy in range(-14,15):
            for dx in range(-14,15):
                free[center+dy,center+dx]=False
                if (footprint(free,.05,0)[center,center] and
                    footprint(free,.05,ANGLE)[center,center] and
                    not footprint(free,.05,ANGLE/2)[center,center]):
                    found=True; break
                free[center+dy,center+dx]=True
            if found: break
        self.assertTrue(found)
        self.assertFalse(turn_mask(free,.05,0,ANGLE)[center,center])

    def test_search_budget(self):
        image=np.full((60,70),128,np.uint8); image[4:56,4:66]=255
        r=plan_se2(raster(image),(30,30),budget=2)
        self.assertEqual(r.expanded,2); self.assertIn('лимит',r.status)
