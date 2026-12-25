import math
import tempfile
from pathlib import Path
import unittest
from lidar_protocol import Scan
from live_survey import Survey, render, save_snapshot

def frame(stamp,x=0.,frame_id="odom",scan_stamp=None):
    raw={"wall_ms":stamp+10,"odom":{"stamp_ms":stamp,"x":x,"y":0.,"yaw":0.,"frame":frame_id,"child":"base"}}
    scan=Scan(stamp if scan_stamp is None else scan_stamp,0.,.1,.03,.05,50.,(1.,50.),(0.,0.))
    return raw,{"front":scan,"rear":None},0.,0.

class SurveyTests(unittest.TestCase):
    def test_accumulation_and_dedup(self):
        s=Survey()
        self.assertTrue(s.add(*frame(1000)))
        self.assertFalse(s.add(*frame(1000)))
        self.assertTrue(s.add(*frame(1200,.2)))
        self.assertEqual(s.frames,2)
        self.assertEqual(len(s.votes),2)
        self.assertTrue(render(s.snapshot(),400,300).startswith(b"P6\n400 300\n255\n"))
    def test_reject_unsynced_and_stale(self):
        s=Survey()
        self.assertFalse(s.add(*frame(1000,scan_stamp=800)))
        raw,scan,_,_=frame(1000)
        self.assertFalse(s.add(raw,scan,0.,1.))
        self.assertEqual(s.frames,0)
    def test_freeze_discontinuity(self):
        for next_frame in (frame(1200,2.),frame(4000),frame(1200,frame_id="other"),frame(900)):
            s=Survey(); s.add(*frame(1000))
            self.assertFalse(s.add(*next_frame))
            self.assertTrue(s.frozen)
            self.assertFalse(s.add(*frame(1300)))
    def test_no_overwrite_and_format(self):
        s=Survey(); s.add(*frame(1000))
        with tempfile.TemporaryDirectory() as tmp:
            p=Path(tmp)/"survey.diagnostic.json"
            save_snapshot(p,s.snapshot())
            import json
            data=json.loads(p.read_text())
            self.assertFalse(data["navigation_usable"])
            self.assertNotIn("map_id",data)
            with self.assertRaises(FileExistsError): save_snapshot(p,s.snapshot())

if __name__=="__main__": unittest.main()
