import unittest
import base64
import json
from pathlib import Path
import tempfile
from lidar_protocol import HEADER,parse_record,PREFIX
from live_survey import Survey
from icp_review import read_scanlog
from struct import pack
import numpy as np
from icp_review import align,correct,apply
from mappinglog_review import Scan

class ICPReviewTests(unittest.TestCase):
    def setUp(self):
        rng=np.random.default_rng(42)
        self.p=rng.uniform(-2,2,(280,2))
    def test_correct_small_rigid_error(self):
        p=self.p
        q=apply(p,.025,np.array([.07,-.06]))
        result=align(q,p,(0.,0.))
        self.assertIsNotNone(result)
        a,t,rms=result
        corrected=apply(q,a,t)
        self.assertLess(float(np.sqrt(np.mean((corrected-p)**2))),.015)
        self.assertLess(rms,.02)
    def test_no_overlap_or_degenerate(self):
        self.assertIsNone(align(self.p+10,self.p,(0.,0.)))
        p=np.column_stack((np.linspace(-2,2,100),np.zeros(100)))
        self.assertIsNone(align(p+.08,p,(0.,0.)))
    def test_paired_scan_shared_correction(self):
        a,b=self.p[:140],self.p[140:]
        q=apply(self.p,.02,np.array([.08,-.06]))
        data=[Scan(1.,(-.4,0.),tuple(map(tuple,a))),Scan(1.01,(.4,0.),tuple(map(tuple,b))),
              Scan(1.2,(-.4,0.),tuple(map(tuple,q[:140]))),Scan(1.21,(.4,0.),tuple(map(tuple,q[140:])))]
        r=correct(data)
        self.assertEqual(len(r.scans),4)
        self.assertEqual(r.anchors,1)
        self.assertEqual(r.accepted,1)
        self.assertAlmostEqual(np.linalg.norm(np.array(r.scans[2].origin)-r.scans[3].origin),.8)
    def test_keyframe_capture_roundtrip(self):
        def sample(stamp,x):
            header=HEADER.pack(0,0,stamp,0.,.39,.01,0.,.03,.05,50.,40)
            encoded=base64.b64encode(header+pack("<80f",*([1.]*40+[0.]*40))).decode()
            raw={"schema":1,"wall_ms":stamp+10,"scans":{"front":encoded,"rear":None},
                 "odom":{"stamp_ms":stamp,"x":x,"y":0.,"yaw":0.,"frame":"odom","child":"base"}}
            return parse_record(PREFIX+json.dumps(raw).encode())
        survey=Survey()
        for stamp,x in ((1000,0.),(1200,.01),(1400,.10)):
            raw,scans=sample(stamp,x)
            self.assertTrue(survey.add(raw,scans,0.,0.))
        self.assertEqual(len(survey.keyframes),2)
        with tempfile.TemporaryDirectory() as d:
            p=Path(d)/"capture.jsonl"
            p.write_text("".join(survey.keyframes))
            scans=read_scanlog(p)
            self.assertEqual(len(scans),2)
            self.assertAlmostEqual(scans[1].origin[0]-scans[0].origin[0],.1)
            self.assertEqual(len(scans[0].points),40)

    def test_already_aligned(self):
        r=correct([Scan(1.,(0.,0.),tuple(map(tuple,self.p))),Scan(1.2,(0.,0.),tuple(map(tuple,self.p)))])
        self.assertEqual(r.stable,1)
        self.assertEqual(r.accepted,0)

if __name__=="__main__": unittest.main()
