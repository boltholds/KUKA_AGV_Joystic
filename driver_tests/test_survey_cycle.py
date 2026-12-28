import unittest
from unittest.mock import patch
from survey_cycle import SurveyCycle
from survey_se2 import plan_se2


class SurveyCycleTests(unittest.TestCase):
    def test_operator_confirmation_each_route(self):
        s=SurveyCycle()
        initial=s.pose; observed=bytes(s.observed)
        self.assertFalse(s.step())
        self.assertTrue(s.propose())
        self.assertEqual(s.phase,'confirm')
        self.assertEqual(s.pose,initial)
        self.assertEqual(bytes(s.observed),observed)
        self.assertFalse(s.step())
        self.assertTrue(s.approve())
        self.assertFalse(s.approve())
        while s.phase=='moving': self.assertTrue(s.step())
        self.assertEqual(s.completed,1)
        self.assertGreater(s.route_gain,0)
        pose=s.pose
        self.assertTrue(s.propose())
        self.assertFalse(s.step())
        self.assertEqual(s.pose,pose)
        self.assertEqual(s.completed,1)

    def test_cycle_real_observations_only_and_completion(self):
        s=SurveyCycle(); initial=s.observed_percent
        for _ in range(100):
            if not s.propose(): break
            self.assertTrue(s.approve())
            while s.phase=='moving': self.assertTrue(s.step())
            self.assertTrue(all(o==128 or o==t for o,t in zip(s.observed,s.truth.pixels)))
            self.assertEqual(s.total_gain,len(s.observed)-s.observed.count(128))
            self.assertNotEqual(s.phase,'moving')
        self.assertTrue(s.finished,s.status)
        self.assertGreater(s.observed_percent,80)
        self.assertGreater(s.observed_percent,initial)
        self.assertLess(s.observed_percent,100)
        self.assertGreater(s.completed,1)
        self.assertGreater(s.turns,0)
        self.assertEqual(s.scans,len(s.trace))

    def test_excluded_frontier_not_reoffered(self):
        s=SurveyCycle()
        a=plan_se2(s.raster(),s.pose[:2],s.pose[2],require_translation=True)
        self.assertTrue(a.candidates)
        excluded={c.cluster for c in a.candidates}
        b=plan_se2(s.raster(),s.pose[:2],s.pose[2],excluded_clusters=excluded,require_translation=True)
        self.assertFalse(any(c.cluster in excluded for c in b.candidates))

    def test_no_information_gain_excludes_frontier_on_same_snapshot(self):
        s=SurveyCycle()
        self.assertTrue(s.propose())
        cluster=s.candidate.cluster; original=bytes(s.observed)
        self.assertTrue(s.approve())
        with patch.object(s,'scan',return_value=0):
            while s.phase=='moving': self.assertTrue(s.step())
        self.assertEqual(bytes(s.observed),original)
        self.assertIn(cluster,s.excluded)
        if s.propose():
            self.assertTrue(all(c.cluster!=cluster for c in s.report.candidates))

    def test_invalid_selection_does_not_change_goal(self):
        s=SurveyCycle()
        self.assertFalse(s.select(0))
        self.assertTrue(s.propose())
        goal=s.candidate
        self.assertFalse(s.select(-1))
        self.assertEqual(goal,s.candidate)
        s.approve()
        self.assertFalse(s.select(0))
