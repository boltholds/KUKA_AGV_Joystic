import json
import tempfile
import zipfile
from pathlib import Path
import unittest
from unittest.mock import patch
import numpy as np
from pose_graph import Edge, PoseGraph, compose, relative, optimize, objective, match_loop
from live_slam import IncrementalSLAM, Occupancy, save_preview


def sample(seed=42):
    p=np.random.default_rng(seed).uniform(-2,2,(180,2))
    return np.stack((np.zeros_like(p),p),axis=1)


def route():
    # Synthetic square with accumulating odometric drift, return to start.
    true=np.array([(0,0,0),(.25,0,0),(.5,0,0),(.75,0,0),(1,0,0),
                   (1,.25,0),(1,.5,0),(1,.75,0),(1,1,0),(.75,1,0),(.5,1,0),
                   (.25,1,0),(0,1,0),(0,.75,0),(0,.5,0),(0,.25,0),(0,0,0)],float)
    return true+np.linspace(0,1,len(true))[:,None]*np.array([.08,-.06,.025])


def observations():
    poses=route(); drift=np.linspace(0,1,len(poses))[:,None]*np.array([.08,-.06,.025])
    for pose,true in zip(poses,poses-drift):
        beams=sample(); beams[:,1,:]-=true[:2]
        yield pose,beams


class PoseGraphTests(unittest.TestCase):
    def test_se2_and_optimization(self):
        a=(1.,2.,.7); b=(-.3,1.,-.9)
        np.testing.assert_allclose(compose(a,relative(a,b)),b,atol=1e-12)
        p=route(); edges=[Edge(i-1,i,relative(p[i-1],p[i])) for i in range(1,len(p))]
        edges.append(Edge(0,len(p)-1,np.zeros(3),True))
        result=optimize(p,edges)
        self.assertIsNotNone(result)
        np.testing.assert_array_equal(result[0],p[0])
        self.assertLess(objective(result,edges),objective(p,edges)*.1)
        self.assertLess(np.linalg.norm(result[-1]),.02)

    def test_scan_loop_match(self):
        pts=sample()[:,1,:]
        m=match_loop(pts,pts,np.array([.08,-.06,.025]))
        self.assertIsNotNone(m)
        self.assertLess(np.linalg.norm(m[0]),.02)
        self.assertIsNone(match_loop(pts,pts+10,np.zeros(3)))
        line=np.column_stack((np.linspace(-2,2,100),np.zeros(100)))
        self.assertIsNone(match_loop(line,line,np.zeros(3)))

    def test_loop_is_detected_on_revisit_and_replayed(self):
        slam=IncrementalSLAM(); p=route(); beams=sample()
        for pose,beams in observations():
            slam.graph.record(pose,beams)
            slam.accepted+=1
            slam.trail.append(tuple(pose))
        self.assertGreaterEqual(slam.graph.loops,1)
        self.assertFalse(slam.loop_applied)
        self.assertTrue(slam.finalize())
        self.assertTrue(slam.loop_applied)
        self.assertEqual(len(slam.trail),len(p))
        self.assertLess(np.linalg.norm(slam.trail[-1]),.04)
        self.assertTrue(slam.cells)
        with tempfile.TemporaryDirectory() as tmp:
            path=Path(tmp)/'final.zip'
            save_preview(path,{'occupancy':slam.cells,'slam_accepted':slam.accepted,
                              'slam_rejected':0,'loop_closure':slam.loop_applied,
                              'loop_constraints':slam.graph.loops,'graph_nodes':len(slam.graph.poses),
                              'loop_result':slam.loop_result})
            with zipfile.ZipFile(path) as z:
                meta=json.loads(z.read('provenance.json'))
                self.assertTrue(meta['loop_closure'])
                self.assertFalse(meta['navigation_usable'])
                self.assertEqual(meta['loop_constraints'],slam.graph.loops)

    def test_no_partial_mutation_when_replay_fails(self):
        slam=IncrementalSLAM(); beams=sample()
        slam.grid.integrate([((0.,0.),(.25,0.))]); slam.cells=slam.grid.snapshot()
        before=slam.cells; grid=slam.grid
        for pose,beams in observations():
            slam.graph.record(pose,beams); slam.accepted+=1
        self.assertGreater(slam.graph.loops,0)
        with patch.object(Occupancy,'integrate',return_value=False):
            self.assertFalse(slam.finalize())
        self.assertIs(slam.grid,grid); self.assertEqual(slam.cells,before)
        self.assertFalse(slam.loop_applied)

    def test_history_limit_disables_refinement(self):
        g=PoseGraph(); b=sample()
        with patch('pose_graph.MAX_OBSERVATIONS',1):
            g.record((0.,0.,0.),b); g.record((.2,0.,0.),b)
        self.assertTrue(g.truncated); self.assertIsNone(g.refine())

    def test_inconsistent_constraint_rejected(self):
        p=route(); edges=[Edge(i-1,i,relative(p[i-1],p[i])) for i in range(1,len(p))]
        edges.append(Edge(0,len(p)-1,np.array([2.,0.,0.]),True))
        self.assertIsNone(optimize(p,edges))
