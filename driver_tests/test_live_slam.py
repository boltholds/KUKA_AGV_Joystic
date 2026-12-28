import json
import math
from pathlib import Path
import tempfile
import unittest
import zipfile
from unittest.mock import patch

import numpy as np
from lidar_protocol import Scan
from live_slam import IncrementalSLAM, Occupancy, cell, raster, ray, state, save_preview
from live_survey import Survey, render


def room(stamp):
    # Asymmetric scan with realistic angular order, two walls and features.
    angles=np.linspace(-1.9,1.9,721)
    ranges=2.3+.38*np.sin(3*angles)+.27*np.cos(7*angles)
    return Scan(stamp,float(angles[0]),float(angles[1]-angles[0]),.033,.05,50.,tuple(ranges),tuple(np.zeros(len(ranges))))


class LiveSLAMTests(unittest.TestCase):
    def test_correct_drift_and_reject_bad_overlap(self):
        slam=IncrementalSLAM()
        self.assertTrue(slam.update({'front':room(1000)},(0.,0.,0.),1000))
        self.assertTrue(slam.update({'front':room(1400)},(.08,-.06,.025),1400))
        self.assertLess(math.hypot(*slam.pose[:2]),.035)
        self.assertLess(abs(slam.pose[2]),.02)
        before=slam.cells; pose=slam.pose; count=len(slam.reference)
        self.assertFalse(slam.update({'front':room(1800)},(3.,4.,0.),1800))
        self.assertEqual(slam.cells,before)
        self.assertEqual(slam.pose,pose)
        self.assertEqual(len(slam.reference),count)
        self.assertEqual(slam.rejected,1)

    def test_ray_evidence_and_dynamic_obstacle(self):
        grid=Occupancy(); near=((0.,0.),(.25,0.)); far=((0.,0.),(1.,0.))
        self.assertTrue(grid.integrate([near]*20))
        self.assertEqual(state(grid.scores[cell(.25,0.)]),128) # one frame, not repeated votes
        grid.integrate([near])
        self.assertEqual(state(grid.scores[cell(.25,0.)]),0)
        for _ in range(6): grid.integrate([far])
        self.assertEqual(state(grid.scores[cell(.25,0.)]),255)
        self.assertEqual(state(grid.scores[cell(1.,0.)]),0)
        self.assertNotIn(cell(1.,.1),grid.scores)

    def test_hit_wins_and_limit_atomic(self):
        grid=Occupancy(); grid.integrate([((0.,0.),(.25,0.)),((0.,0.),(1.,0.))])
        self.assertEqual(grid.scores[cell(.25,0.)],3)
        old=dict(grid.scores)
        with patch('live_slam.MAX_CELLS',len(old)):
            self.assertFalse(grid.integrate([((0.,0.),(0.,1.))]))
        self.assertEqual(grid.scores,old)
        self.assertEqual(list(ray((2,2),(0,0))),[(2,2),(1,1)])

    def test_orientation_export_and_no_overwrite(self):
        cells=((-2,-1,255),(-1,1,0))
        image,origin=raster(cells)
        self.assertEqual(origin,(-.1,-.05))
        self.assertEqual(image.tolist(),[[128,0],[128,128],[255,128]])
        with tempfile.TemporaryDirectory() as tmp:
            p=Path(tmp)/'survey.slam.zip'
            snapshot={'occupancy':cells,'slam_accepted':3,'slam_rejected':1}
            save_preview(p,snapshot)
            with zipfile.ZipFile(p) as z:
                self.assertEqual(z.read('preview.pgm'),b'P5\n2 3\n255\n'+image.tobytes())
                meta=json.loads(z.read('provenance.json'))
                self.assertFalse(meta['navigation_usable']); self.assertFalse(meta['loop_closure'])
                self.assertEqual(meta['origin'],[-.1,-.05])
            with self.assertRaises(FileExistsError): save_preview(p,snapshot)

    def test_survey_pipeline(self):
        survey=Survey()
        for stamp in (1000,1400,1800):
            raw={'wall_ms':stamp+10,'odom':{'stamp_ms':stamp,'x':0.,'y':0.,'yaw':0.,'frame':'odom','child':'base'}}
            self.assertTrue(survey.add(raw,{'front':room(stamp)},0.,0.))
        snap=survey.snapshot(); self.assertEqual(snap['slam_accepted'],3)
        self.assertEqual(snap['occupancy_resolution'],.05)
        self.assertIn(0,{v for x,y,v in snap['occupancy']})
        self.assertIn(255,{v for x,y,v in snap['occupancy']})
        self.assertTrue(render(snap,200,100).startswith(b'P6\n200 100\n255\n'))
