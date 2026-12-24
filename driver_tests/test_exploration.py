import unittest
from saved_map import SavedMap
from exploration import plan_frontier

def room(width=80,height=60,wall=False):
    a=bytearray([128])*(width*height)
    for y in range(5,height-5):
        for x in range(5,width-5):
            a[y*width+x]=255
    if wall:
        for y in range(height):
            a[y*width+width//2]=0
    return SavedMap("room",width,height,.1,(0.,0.,0.),bytes(a))

class ExplorationTests(unittest.TestCase):
    def test_candidate_remains_inside_known_free_footprint(self):
        m=room()
        plan=plan_frontier(m,(40,30))
        self.assertGreater(len(plan.path),1)
        self.assertEqual(plan.path[0],(40,30))
        self.assertIsNotNone(plan.frontier)
        r=plan.radius_cells
        for x,y in plan.path:
            for yy in range(y-r,y+r+1):
                for xx in range(x-r,x+r+1):
                    self.assertEqual(m.pixels[yy*m.width+xx],255)
        for a,b in zip(plan.path,plan.path[1:]):
            self.assertEqual(abs(a[0]-b[0])+abs(a[1]-b[1]),1)
        self.assertLess(plan.observed_percent,100)

    def test_unknown_start_and_near_wall_rejected(self):
        m=room()
        for start in ((0,0),(5,30)):
            p=plan_frontier(m,start)
            self.assertFalse(p.path)
            self.assertIn("crosses",p.status)

    def test_barrier_never_crossed(self):
        m=room(wall=True)
        p=plan_frontier(m,(24,30))
        self.assertTrue(p.path)
        self.assertTrue(all(x+p.radius_cells<40 for x,y in p.path))

    def test_complete_map_has_no_frontier(self):
        m=SavedMap("full",80,60,.1,(0.,0.,0.),bytes([255])*4800)
        p=plan_frontier(m,(40,30))
        self.assertFalse(p.path)
        self.assertEqual(p.observed_percent,100)

    def test_uncertain_shades_are_blocked(self):
        m=SavedMap("bad",80,60,.1,(0.,0.,0.),bytes([254])*4800)
        self.assertFalse(plan_frontier(m,(40,30)).path)
