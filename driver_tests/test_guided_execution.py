import unittest
from unittest.mock import patch
import numpy as np
from guided_execution import GuidedSimulation, closer_route
from guided_mapping import footprint_mask, zone_masks

class GuidedExecutionTests(unittest.TestCase):
    def run_until_stopped(self,s):
        for i in range(500):
            s.step()
            if s.status!="running":
                return
        self.fail("execution did not finish in test budget")

    def test_operator_goals_map_grows_and_motion_only_in_observed_cells(self):
        s=GuidedSimulation()
        initial=s.observed_percent
        goals=((40,36),(60,36),(80,36))
        s.set_task(goals)
        last=s.position
        for _ in range(200):
            r=s.raster()
            mask,_=footprint_mask(r,*zone_masks(r))
            s.step()
            x,y=s.position
            self.assertTrue(mask[y,x])
            self.assertLessEqual(abs(x-last[0])+abs(y-last[1]),1)
            last=s.position
            if s.status!="running":break
        self.assertEqual(s.status,"complete")
        self.assertEqual(s.reached,3)
        trace=list(s.trace)
        self.assertEqual([trace.index(g) for g in goals],sorted(trace.index(g) for g in goals))
        self.assertGreater(s.observed_percent,initial)
        self.assertAlmostEqual(s.distance_m,13.6)

    def test_forbidden_goal_is_not_executed(self):
        s=GuidedSimulation()
        s.set_task([(40,36)],forbidden=[((35,30),(45,30),(45,42),(35,42))])
        s.step()
        self.assertEqual(s.status,"goal_blocked")
        self.assertEqual(s.position,(12,36))

    def test_allowed_zone_limits_approach(self):
        s=GuidedSimulation()
        s.set_task([(26,36),(80,36)],allowed=[((5,25),(40,25),(40,47),(5,47))])
        self.run_until_stopped(s)
        self.assertEqual(s.reached,1)
        self.assertEqual(s.status,"goal_blocked")
        self.assertEqual(s.position,(26,36))

    def test_no_motion_before_task_or_after_completion(self):
        s=GuidedSimulation()
        s.step()
        self.assertEqual(s.position,(12,36))
        s.set_task([(12,36)])
        s.step();s.step()
        self.assertEqual(s.status,"complete")
        self.assertEqual(s.steps,0)

    def test_no_known_approach_means_pending(self):
        s=GuidedSimulation()
        s.set_task([(80,36)])
        with patch("guided_execution.plan_guided") as p,patch("guided_execution.closer_route",return_value=()):
            p.return_value.complete=False
            s.step()
        self.assertEqual(s.status,"pending")
        self.assertEqual(s.steps,0)

    def test_closer_route_does_not_cross_mask(self):
        mask=np.zeros((8,8),dtype=bool)
        mask[3,1:5]=True
        p=closer_route(mask,(1,3),(7,3))
        self.assertEqual(p,((1,3),(2,3),(3,3),(4,3)))
        self.assertEqual(closer_route(mask,(4,3),(7,3)),())

    def test_step_limit(self):
        s=GuidedSimulation()
        s.set_task([(80,36)])
        with patch("guided_execution.MAX_STEPS",1):
            s.step();s.step()
        self.assertEqual(s.status,"limit")
        self.assertEqual(s.steps,1)
