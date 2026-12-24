import unittest
from unittest.mock import patch
import numpy as np
from saved_map import SavedMap
from guided_mapping import (plan_guided, zone_masks, footprint_mask, polygon_masks,
                            validate_polygon, draft_document)


def room(w=80,h=60,fill=255,obstacles=()):
    a=np.full((h,w),fill,dtype=np.uint8)
    for x,y,value in obstacles:a[y,x]=value
    return SavedMap("room",w,h,.1,(0.,0.,0.),a.tobytes())


class GuidedTests(unittest.TestCase):
    def test_order_and_shortest_route(self):
        r=room()
        goals=((20,30),(50,40),(30,20))
        p=plan_guided(r,(10,30),goals)
        self.assertTrue(p.complete)
        self.assertEqual(p.reached,3)
        idx=[p.path.index(g) for g in goals]
        self.assertEqual(idx,sorted(idx))
        self.assertEqual(len(p.path)-1,90)
        for a,b in zip(p.path,p.path[1:]):
            self.assertEqual(abs(a[0]-b[0])+abs(a[1]-b[1]),1)

    def test_occupied_detour_whole_footprint(self):
        r=room(obstacles=((40,y,0) for y in range(12,40)))
        p=plan_guided(r,(20,30),((60,30),))
        self.assertTrue(p.complete)
        self.assertGreater(p.length_m,4)
        for x,y in p.path:
            for yy in range(y-p.radius_cells,y+p.radius_cells+1):
                for xx in range(x-p.radius_cells,x+p.radius_cells+1):
                    self.assertEqual(r.pixels[yy*r.width+xx],255)

    def test_unknown_goal_pending_and_order_not_skipped(self):
        r=room(obstacles=[(50,30,128)])
        p=plan_guided(r,(10,30),((20,30),(50,30),(30,30)))
        self.assertEqual(p.status,"goal_blocked")
        self.assertEqual(p.reached,1)
        self.assertEqual(p.path[-1],(20,30))
        self.assertFalse(p.complete)

    def test_intermediate_gray_blocked(self):
        r=room(obstacles=[(15,30,254)])
        p=plan_guided(r,(10,30),((30,30),))
        self.assertEqual(p.status,"start_blocked")
        self.assertFalse(p.path)

    def test_disconnected_goal(self):
        r=room(obstacles=((40,y,0) for y in range(60)))
        p=plan_guided(r,(20,30),((60,30),))
        self.assertEqual(p.status,"unreachable")
        self.assertEqual(p.reached,0)

    def test_forbidden_zone_precedence_and_footprint(self):
        r=room()
        allowed=(((2,2),(77,2),(77,57),(2,57)),)
        forbidden=(((35,20),(45,20),(45,40),(35,40)),)
        p=plan_guided(r,(20,30),((60,30),),allowed,forbidden)
        self.assertTrue(p.complete)
        permitted,blocked=zone_masks(r,allowed,forbidden)
        mask,_=footprint_mask(r,permitted,blocked)
        self.assertTrue(all(mask[y,x] for x,y in p.path))
        self.assertTrue(blocked[20,35])
        self.assertFalse(permitted[2,2])

    def test_goal_outside_polygon(self):
        r=room()
        allowed=(((2,2),(38,2),(38,57),(2,57)),)
        p=plan_guided(r,(20,30),((60,30),),allowed)
        self.assertEqual(p.status,"goal_blocked")

    def test_thin_diagonal_blocks_touching_cells(self):
        a,b=polygon_masks(((2,2),(12,12),(12,13)),20,20)
        self.assertTrue(b[5,6]);self.assertTrue(b[6,5])
        self.assertFalse(a[5,6])

    def test_polygons_invalid_and_concave(self):
        for vertices in (((1,1),(8,8),(1,8),(8,1)),((1,1),(3,3),(5,5)),((1,1),(8,1),(4,1),(4,8))):
            with self.assertRaises(ValueError):validate_polygon(vertices,20,20)
        a,b=polygon_masks(((1,1),(18,1),(18,5),(5,5),(5,18),(1,18)),20,20)
        self.assertTrue(a[3,3]);self.assertFalse(b[10,10])

    def test_no_candidate_cells_in_sparse_raster(self):
        p=plan_guided(room(fill=128),(20,30),((50,30),))
        self.assertEqual(p.candidate_cells,0)
        self.assertEqual(p.status,"start_blocked")

    def test_budget_limit(self):
        with patch("guided_mapping.MAX_EXPANSIONS",1):
            p=plan_guided(room(),(10,30),((60,30),))
        self.assertEqual(p.status,"budget")
        self.assertEqual(p.reached,0)

    def test_export_not_navigation(self):
        m=draft_document(room(),{"kind":"test"},(10,30),[(20,30)],[],[])
        self.assertFalse(m["navigation_enabled"])
        self.assertFalse(m["registered"])
        self.assertEqual(len(m["raster"]["pixel_sha256"]),64)
        self.assertNotIn("path",m)

    def test_limits(self):
        with self.assertRaises(ValueError):plan_guided(room(),(0,0),[(1,1)]*21)
        with self.assertRaises(ValueError):plan_guided(room(),(-1,0),[(1,1)])
