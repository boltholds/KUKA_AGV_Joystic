import unittest
from auto_mapping import Simulation,diagnostic_lines
from exploration import plan_frontier

class AutoMappingTests(unittest.TestCase):
    def test_scanning_and_path(self):
        s=Simulation(); initial=s.observed_percent
        for _ in range(150):
            old=s.position
            s.step()
            self.assertLessEqual(abs(old[0]-s.position[0])+abs(old[1]-s.position[1]),1)
            x,y=s.position; self.assertEqual(s.truth.pixels[y*s.truth.width+x],255)
        self.assertGreater(s.observed_percent,initial)
        self.assertGreater(s.distance_m,0)
        self.assertGreater(s.replans,1)

    def test_complete_run_keeps_clearance(self):
        s=Simulation()
        radius=plan_frontier(s.raster(),s.position).radius_cells
        w=s.truth.width
        for _ in range(2500):
            s.step()
            x,y=s.position
            for yy in range(y-radius,y+radius+1):
                self.assertEqual(s.truth.pixels[yy*w+x-radius:yy*w+x+radius+1],
                                 bytes([255])*(2*radius+1))
            if s.finished:
                break
        self.assertTrue(s.finished)
        self.assertIn("Нет доступных фронтиров",s.status)
        self.assertGreater(s.observed_percent,80)
        self.assertLess(s.observed_percent,100)

    def test_deterministic(self):
        a,b=Simulation(),Simulation()
        for _ in range(15): a.step(); b.step()
        self.assertEqual(a.trace,b.trace)
        self.assertEqual(a.observed,b.observed)

    def test_excluded_candidate(self):
        s=Simulation()
        first=plan_frontier(s.raster(),s.position)
        self.assertTrue(first.path)
        next_plan=plan_frontier(s.raster(),s.position,excluded={first.path[-1]})
        self.assertNotEqual(first.path,next_plan.path)

    def test_read_only_status(self):
        result=diagnostic_lines({"planningStatus":({"safe_status":0,"remote_control_status":0},9),
                                 "app_running_status":({"error_code":[33281,0]},9)},10)
        self.assertIn("0x8201",result)
        self.assertIn("safe_status=0",result)
        self.assertIn("НЕ реализовано",result)
        self.assertIn("нет свежих данных",diagnostic_lines({},10))
        self.assertNotIn("0x8201",diagnostic_lines({"app_running_status":({"error_code":[33281]},0)},10))
