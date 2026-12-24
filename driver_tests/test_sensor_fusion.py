import math
import gzip
import json
import tempfile
from pathlib import Path
import unittest
import numpy as np
from sensor_fusion import PlanarEKF, simulate, wrap, diagnostics, load_recording

class SensorFusionTests(unittest.TestCase):
    def test_synthetic_rmse(self):
        traces, rmse, accepted, rejected, P = simulate()
        self.assertEqual(len(traces['truth']),601)
        self.assertLess(rmse['ekf'],rmse['odom'])
        self.assertGreater(accepted,0)
        self.assertGreaterEqual(np.linalg.eigvalsh(P).min(),0)
        self.assertTrue(np.allclose(P,P.T))

    def test_heading_wrap(self):
        f=PlanarEKF()
        f.x[2]=math.pi-.01
        self.assertTrue(f.correct([0,0,-math.pi+.01],np.eye(3)*.001))
        self.assertLess(abs(wrap(f.x[2]-math.pi)),.02)

    def test_outlier(self):
        f=PlanarEKF()
        self.assertFalse(f.correct([100,100,0],np.eye(3)*.01))
        self.assertTrue(np.all(f.x==0))

    def test_recorded_duplicate_diagnostics(self):
        rows=[]
        for i in range(3):
            hdr={"stamp":{"sec":1,"nanosec":i*20_000_000}}
            v={"x":0.,"y":0.,"z":0.}
            q={**v,"w":1.}
            a={**v,"z":1.}
            d={"header":hdr,"orientation":q,"angular_velocity":v,"linear_acceleration":a}
            od={"header":hdr,"pose":{"pose":{"position":v,"orientation":q}},
                "twist":{"twist":{"angular":v}}, "linear_acceleration":a}
            loc={"header":hdr,"kuka_pose":{"x":3.,"y":4.,"theta":0.},
                 "map_id":1,"kuka_localizer_pose_quality":2,"fps":0}
            ext={"map_match_rate":18,"pose_confidence":100,"pose_source":0}
            for k,data in (("imu_raw",d),("odom_raw",od),("localizer_pose",loc),("localizer_pose_ext",ext)):
                rows.append(dict(topic=k,received_ns=1_000_000_000+i*20_000_000,data=data))
        with tempfile.TemporaryDirectory() as tmp:
            p=Path(tmp)/"sample.jsonl.gz"
            with gzip.open(p,"wt") as f:
                for r in rows:f.write(json.dumps(r)+"\n")
            result=diagnostics(load_recording(p))
            self.assertEqual(result["matched"],3)
            self.assertEqual(result["duplicate"],dict(orientation=3,angular_velocity=3,linear_acceleration=3))
            self.assertEqual(result["localizer_extent"],0)
            self.assertAlmostEqual(result["timing"]["imu_raw"]["hz"],50)
            self.assertIsNone(result["timing"]["localizer_pose_ext"]["age_ms"])
