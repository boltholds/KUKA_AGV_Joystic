import math
import unittest
from robot_shadow import MotionShadow

class ShadowTests(unittest.TestCase):
    def setUp(self): self.shadow=MotionShadow()
    def sample(self,t,seq,v=.03,w=0.,**kwargs):
        data=dict(fused_v=v,fused_w=w,**kwargs)
        self.shadow.observe(data,t,t,seq)
    def test_linear_feedback(self):
        for i in range(11): self.sample(i*.1,i+1)
        self.assertAlmostEqual(self.shadow.pose[0],.03)
        self.assertAlmostEqual(self.shadow.pose[1],0.)
        self.assertEqual(self.shadow.velocities(1.),(.03,0.))
    def test_rotation(self):
        for i in range(11): self.sample(i*.1,i+1,0.,.03)
        self.assertAlmostEqual(self.shadow.pose[2],.03)
        self.assertEqual(self.shadow.pose[:2],(0.,0.))
    def test_stale_no_extrapolation(self):
        self.sample(0,1); self.sample(.1,2)
        pose=self.shadow.pose
        self.assertFalse(self.shadow.fresh(1.1)); self.assertEqual(self.shadow.velocities(1.1),(None,None))
        self.assertEqual(self.shadow.pose,pose)
        self.sample(3.,3); self.assertEqual(self.shadow.pose,pose)
        self.assertEqual(self.shadow.breaks,1)
    def test_sequence_gap_breaks_trail(self):
        self.sample(0,1); self.sample(.1,2); self.sample(.2,4); self.sample(.3,5)
        self.assertAlmostEqual(self.shadow.pose[0],.006)
        self.assertEqual(len(self.shadow.segments()),2)
    def test_invalid_and_missing_feedback(self):
        self.sample(0,1); self.sample(.1,2,v=float('nan')); self.sample(.2,3)
        self.assertEqual(self.shadow.pose,(0.,0.,0.))
        self.sample(.3,4,v=1e300); self.assertEqual(self.shadow.velocities(.3),(None,None))
    def test_map_pose_requires_localizer(self):
        self.sample(0,1,localizer_normal=False,agv_x=33.,agv_y=50.,agv_h=.1)
        self.assertIsNone(self.shadow.mapped_pose(0))
        self.sample(.1,2,localizer_normal=True,agv_x=33.,agv_y=50.,agv_h=.1)
        self.assertEqual(self.shadow.mapped_pose(.1),(33.,50.,.1))
        self.assertIsNone(self.shadow.mapped_pose(1.))
    def test_disconnect_and_reset(self):
        self.sample(0,1); self.sample(.1,2); self.shadow.disconnect(); self.sample(10,1)
        self.assertAlmostEqual(self.shadow.pose[0],.003)
        self.shadow.reset(); self.assertEqual(self.shadow.pose,(0.,0.,0.))
    def test_legacy_sample_has_no_time_integration(self):
        self.shadow.observe({'fused_v':.03,'fused_w':0.},0,None,None)
        self.shadow.observe({'fused_v':.03,'fused_w':0.},.1,None,None)
        self.assertEqual(self.shadow.pose,(0.,0.,0.))
