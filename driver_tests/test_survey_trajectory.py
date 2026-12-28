import math
import unittest
from survey_trajectory import segments,route_stats,arrow_samples


class TrajectoryTests(unittest.TestCase):
    def test_group_forward_reverse_and_turn(self):
        poses=((0,0,0.),(1,0,0.),(2,0,0.),(1,0,0.),
               (1,0,math.pi/4),(1,0,math.pi/2),(1,-1,math.pi/2))
        s=segments(poses)
        self.assertEqual([p.kind for p in s],['forward','reverse','left','forward'])
        self.assertEqual([(p.first,p.last) for p in s],[(0,2),(2,3),(3,5),(5,6)])
        self.assertAlmostEqual(s[2].angle_rad,math.pi/2)
        f,b,t=route_stats(s,.05)
        self.assertAlmostEqual(f,.15); self.assertAlmostEqual(b,.05); self.assertAlmostEqual(t,90.)

    def test_wrap_and_direction(self):
        s=segments(((2,2,7*math.pi/4),(2,2,0.),(2,2,7*math.pi/4),(1,1,7*math.pi/4)))
        self.assertEqual([p.kind for p in s],['left','right','reverse'])
        self.assertAlmostEqual(s[0].angle_rad,math.pi/4)
        self.assertAlmostEqual(s[1].angle_rad,-math.pi/4)

    def test_zero_and_no_fake_lateral_move(self):
        self.assertFalse(segments(((0,0,0.),)))
        self.assertFalse(segments(((0,0,0.),(0,0,0.))))
        with self.assertRaises(ValueError): segments(((0,0,0.),(0,1,0.)))

    def test_arrows_respect_polyline_and_travel_direction(self):
        self.assertEqual(arrow_samples(((0,0),(5,0))),())
        a=arrow_samples(((0,0),(90,0),(90,-90)),spacing=38)
        self.assertTrue(any(x<90 and y==0 and ux==1 for x,y,ux,uy in a))
        self.assertTrue(any(x==90 and y<0 and uy==-1 for x,y,ux,uy in a))
        self.assertEqual(arrow_samples(((50,0),(0,0)),spacing=45),((25.,0.,-1.,0.),))


class PlaybackTests(unittest.TestCase):
    def test_exact_start_and_goal_with_intermediate_rotation(self):
        from survey_trajectory import Playback
        p=((5,8,math.pi/2),(5,7,math.pi/2),(5,7,math.pi/4),(6,6,math.pi/4))
        playback=Playback(p,.05)
        self.assertEqual(playback.at(0).pose,p[0])
        t=(playback.times[1]+playback.times[2])/2
        f=playback.at(t)
        self.assertEqual(f.pose[:2],p[1][:2])
        self.assertAlmostEqual(f.pose[2],3*math.pi/8)
        self.assertEqual(playback.at(playback.duration).pose,p[-1])
        self.assertTrue(playback.at(playback.duration+1).finished)

    def test_wrap_and_reverse_keep_orientation(self):
        from survey_trajectory import Playback
        p=((4,2,7*math.pi/4),(4,2,0.),(3,2,0.))
        playback=Playback(p,.05)
        self.assertAlmostEqual(playback.at(playback.times[1]/2).pose[2],15*math.pi/8)
        f=playback.at((playback.times[1]+playback.times[2])/2)
        self.assertEqual(f.pose,(3.5,2.,0.))
        self.assertFalse(f.finished)

    def test_one_pose(self):
        from survey_trajectory import Playback
        p=Playback(((3,4,0.),),.05)
        self.assertTrue(p.at(0).finished)
        self.assertEqual(p.at(1).pose,(3,4,0.))


class PreviewIntegrationTests(unittest.TestCase):
    def test_planner_path_preserves_start_and_final_pose(self):
        import numpy as np
        from auto_mapping import Raster
        from survey_se2 import plan_se2
        from survey_trajectory import Playback
        image=np.full((70,90),128,np.uint8); image[5:65,5:85]=255
        model=Raster(90,70,.05,image.tobytes())
        start=(30,35); yaw=.17
        report=plan_se2(model,start,yaw)
        self.assertTrue(report.candidates)
        for c in report.candidates:
            p=Playback(c.poses,model.resolution)
            self.assertEqual(p.at(0).pose,(*start,yaw))
            self.assertEqual(p.at(p.duration).pose,c.poses[-1])
            f,b,_=route_stats(p.parts,model.resolution)
            self.assertAlmostEqual(f+b,c.length_m)

    def test_dialog_starts_from_selected_pose_and_rejects_stale_path(self):
        from unittest.mock import Mock
        from types import SimpleNamespace
        from survey_frontier_panel import SurveyFrontierDialog
        d=SurveyFrontierDialog.__new__(SurveyFrontierDialog)
        d.busy=d.live=d.invalid=False
        d.start=(4,9); d.yaw=math.pi/2
        d.selected=lambda:SimpleNamespace(poses=((4,9,math.pi/2),(4,8,math.pi/2)))
        d.model=SimpleNamespace(resolution=.05)
        d.animation_id=None; d.stop_sim=Mock(); d.window=Mock(); d.handoff_button=Mock(); d.next_button=Mock()
        from survey_trajectory import Itinerary
        d.itinerary=Itinerary()
        d.dock_mode=Mock(); d.dock_mode.get.return_value=False
        d.draw=Mock(); d.status=Mock()
        d.animate()
        self.assertEqual(d.frame.pose,(4,9,math.pi/2))
        d.cancel_playback()
        self.assertIsNone(d.frame)
        d.start=(5,9)
        d.animate()
        self.assertIsNone(d.playback)
        d.status.set.assert_called_once()

    def test_dock_preview_waits_without_interpolating_unknown_gap(self):
        from survey_trajectory import DockPreview
        dock=(2,9,.2)
        route=((10,9,0.),(11,9,0.))
        mission=DockPreview(dock,route,.05)
        self.assertTrue(mission.waiting)
        self.assertEqual(mission.at(0).pose,dock)
        self.assertEqual(mission.at(1e6).pose,dock)
        self.assertFalse(mission.at(1e6).finished)
        self.assertEqual(mission.handoff().pose,route[0])
        self.assertEqual(mission.at(1e6).pose,route[-1])
        self.assertEqual(mission.playback.poses,route)
        with self.assertRaises(ValueError): mission.handoff()

    def test_dock_preview_direct_when_pose_matches(self):
        from survey_trajectory import DockPreview
        route=((10,9,0.),(11,9,0.))
        mission=DockPreview((10,9,math.tau),route,.05)
        self.assertFalse(mission.waiting)
        self.assertEqual(mission.at(0).pose,route[0])
        self.assertTrue(mission.at(1e6).finished)
        self.assertTrue(DockPreview((10,9,math.pi/2),route,.05).waiting)

    def test_dialog_dock_wait_requires_explicit_handoff(self):
        from unittest.mock import Mock
        from types import SimpleNamespace
        from survey_frontier_panel import SurveyFrontierDialog
        d=SurveyFrontierDialog.__new__(SurveyFrontierDialog)
        d.busy=d.live=d.invalid=False
        d.start=(10,9); d.yaw=0.
        d.recorded_start=(2,9); d.recorded_yaw=.2
        d.selected=lambda:SimpleNamespace(poses=((10,9,0.),(11,9,0.)))
        d.model=SimpleNamespace(resolution=.05)
        d.animation_id=None; d.stop_sim=Mock(); d.window=Mock(); d.handoff_button=Mock(); d.next_button=Mock()
        from survey_trajectory import Itinerary
        d.itinerary=Itinerary()
        d.dock_mode=Mock(); d.dock_mode.get.return_value=True
        d.draw=Mock(); d.status=Mock()
        d.animate()
        self.assertEqual(d.frame.pose,(2,9,.2))
        d.advance()
        self.assertEqual(d.frame.pose,(2,9,.2))
        d.window.after.assert_not_called()
        d.confirm_handoff()
        self.assertEqual(d.frame.pose,(10,9,0.))
        d.window.after.assert_called_once()
        d.cancel_playback()
        self.assertIsNone(d.mission)
        d.confirm_handoff()
        d.window.after.assert_called_once()

    def test_itinerary_replans_from_arrival_and_preserves_raster(self):
        from survey_cycle import SurveyCycle
        from survey_se2 import plan_se2
        from survey_trajectory import Itinerary, Playback
        cycle=SurveyCycle()
        model=cycle.raster(); initial=model.pixels
        route=plan_se2(model,cycle.pose[:2],cycle.pose[2],rank_gain=True).candidates[0]
        chain=Itinerary()
        p=Playback(route.poses,model.resolution)
        with self.assertRaises(ValueError): chain.append(route,p.at(0))
        chain.append(route,p.at(p.duration),dock_gap=True)
        self.assertTrue(chain.dock_gap)
        self.assertEqual(chain.pose,route.poses[-1])
        following=plan_se2(model,chain.pose[:2],chain.pose[2],
                           excluded_clusters=chain.excluded,require_translation=True,rank_gain=True)
        self.assertTrue(following.candidates)
        for c in following.candidates:
            self.assertNotEqual(c.cluster,route.cluster)
            self.assertEqual(c.poses[0],chain.pose)
        c=following.candidates[0]
        p2=Playback(c.poses,model.resolution)
        chain.append(c,p2.at(p2.duration))
        self.assertEqual(len(chain.legs),2)
        f,b,_=chain.totals(model.resolution)
        self.assertAlmostEqual(f+b,route.length_m+c.length_m)
        self.assertEqual(model.pixels,initial)
        self.assertEqual(cycle.pose,cycle.trace[0])
        with self.assertRaises(ValueError): chain.append(c,p2.at(p2.duration))

    def test_dialog_next_goal_requires_finished_and_uses_arrival(self):
        from unittest.mock import Mock
        from types import SimpleNamespace
        from survey_frontier_panel import SurveyFrontierDialog
        from survey_trajectory import Itinerary, Playback
        d=SurveyFrontierDialog.__new__(SurveyFrontierDialog)
        d.busy=d.live=d.invalid=False
        d.itinerary=Itinerary()
        d.dock_mode=Mock(); d.dock_mode.get.return_value=False
        d.heading_choice=Mock(); d.compute=Mock()
        route=SimpleNamespace(cluster=3,poses=((2,3,0.),(3,3,0.),(3,3,math.pi/4)))
        d.selected=lambda:route
        p=Playback(route.poses,.05)
        d.frame=p.at(0)
        d.next_goal()
        d.compute.assert_not_called()
        d.frame=p.at(p.duration)
        d.next_goal()
        self.assertEqual((d.start,d.yaw),((3,3),math.pi/4))
        self.assertEqual(d.itinerary.excluded,{3})
        d.compute.assert_called_once_with(preserve=True)
