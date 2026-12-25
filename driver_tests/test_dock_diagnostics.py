import math
import unittest
from dock_diagnostics import load_model, fit_model, transform
from lidar_protocol import parse_record, PREFIX
import json


class TestDockDiagnostics(unittest.TestCase):
    def setUp(self):
        self.model = load_model()

    def test_exact_template(self):
        self.assertEqual(len(self.model.legs), 5)
        ys = [p[1] for l in self.model.legs for p in l]
        self.assertAlmostEqual(max(ys)-min(ys),.495)

    def test_transformed_noisy_shape(self):
        pose = (-1.10,.10,.12)
        pts = [transform(p,pose) for leg in self.model.samples for p in leg]
        pts = [(x+.001*math.sin(i),y+.001*math.cos(i)) for i,(x,y) in enumerate(pts)]
        fit = fit_model(self.model,pts,(-1.,0.,0.))
        self.assertTrue(fit.accepted)
        self.assertLess(math.hypot(fit.pose[0]-pose[0],fit.pose[1]-pose[1]),.025)
        self.assertLess(abs(fit.pose[2]-pose[2]),math.radians(5))
        self.assertGreater(fit.coverage,.9)

    def test_wall_not_a_dock(self):
        pts = [(-1.1,i*.005) for i in range(-100,101)]
        self.assertFalse(fit_model(self.model,pts,(-1.1,0.,0.)).accepted)

    def test_partial_shape_not_a_dock(self):
        pts = [transform(p,(-1.1,0.,0.)) for p in self.model.samples[0]]
        self.assertFalse(fit_model(self.model,pts,(-1.1,0.,0.)).accepted)

    def test_empty_or_outside_search(self):
        self.assertIsNone(fit_model(self.model,[],(-1.,0.,0.)))
        self.assertIsNone(fit_model(self.model,[(5.,5.)],(-1.,0.,0.)))

    def test_optional_native_messages(self):
        base = {"schema":1,"wall_ms":1000,"scans":{"front":None,"rear":None},"odom":None}
        self.assertNotIn("detector",parse_record(PREFIX+json.dumps(base).encode())[0])
        base["detector"] = {"pose":None,"result":{"x":1.,"y":0.,"theta":0.,"score":.9,"received_ms":990}}
        obj,_ = parse_record(PREFIX+json.dumps(base).encode())
        self.assertEqual(obj["detector"]["result"]["score"],.9)
        base["detector"]["result"]["score"] = float("nan")
        with self.assertRaises(ValueError):
            parse_record(PREFIX+json.dumps(base).encode())


if __name__ == "__main__":
    unittest.main()
