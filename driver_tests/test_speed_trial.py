import io
import unittest
from speed_trial import SpeedTrial, FACTSHEET_MAX

class SpeedTrialTests(unittest.TestCase):
    def test_reference_does_not_clip_measurement(self):
        trial=SpeedTrial()
        trial.start(1.8, 10.)
        self.assertTrue(trial.observe({"fused_v":-1.9,"fused_w":0.},10.1,100.,1,10.2))
        self.assertEqual(trial.peak,1.9)
        self.assertEqual(trial.rows[0][-1],1.8)
        out=io.StringIO()
        trial.write_csv(out)
        self.assertIn("fused_v_mps",out.getvalue())
        self.assertIn("-1.9",out.getvalue())
    def test_reject_stale_duplicate_or_invalid(self):
        trial=SpeedTrial()
        trial.start(FACTSHEET_MAX,10.)
        data={"fused_v":.5,"fused_w":0.}
        self.assertFalse(trial.observe(data,9.9,100.,1,10.1))
        self.assertFalse(trial.observe(data,10.1,100.,1,11.))
        self.assertTrue(trial.observe(data,10.1,100.,1,10.2))
        self.assertFalse(trial.observe(data,10.2,100.,1,10.3))
        self.assertFalse(trial.observe({"fused_v":float("nan"),"fused_w":0.},10.2,101.,2,10.3))
        self.assertTrue(trial.observe(data,10.3,100.5,3,10.4))
        self.assertEqual(trial.gaps,1)
        trial.stop()
        self.assertFalse(trial.observe(data,10.5,100.6,4,10.6))
    def test_reference_bounds(self):
        for value in (0.,2.01,float("nan"),True):
            with self.assertRaises(ValueError):
                SpeedTrial().start(value,0.)

if __name__=="__main__": unittest.main()
