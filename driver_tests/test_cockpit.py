import json
import math
from pathlib import Path
import tempfile
import unittest
from types import SimpleNamespace
from unittest.mock import Mock
from map_view import Viewport, MapState, OccupancyMap, AgvIcon, map_identifier
from dashboard import Dashboard
from kuka_joystick import App

class CockpitTests(unittest.TestCase):
    def test_robot_always_centred_and_forward_up(self):
        for yaw in (0., math.pi/2, -math.pi/2, math.pi, .8):
            view=Viewport((5.,7.,yaw),800,600,100.)
            self.assertEqual(view.screen(5.,7.),(400.,300.))
            x,y=view.screen(5+math.cos(yaw),7+math.sin(yaw))
            self.assertAlmostEqual(x,400.)
            self.assertAlmostEqual(y,200.)
            for p in ((0.,0.),(5.,7.),(10.,-50.)):
                actual=view.world(*view.screen(*p))
                self.assertAlmostEqual(actual[0],p[0])
                self.assertAlmostEqual(actual[1],p[1])

    def test_draft_points_bound_to_live_map(self):
        state=MapState(); view=Viewport((1.,2.,0.),600,400,100.)
        self.assertFalse(state.add_waypoint(view,300,100))
        state.observe(view.pose,"room")
        self.assertTrue(state.add_waypoint(view,300,100))
        self.assertEqual(state.waypoints,[(2.,2.)])
        state.observe(None,None)
        self.assertFalse(state.add_waypoint(view,300,100))
        self.assertEqual(state.pose,view.pose)
        state.observe(view.pose,"different")
        self.assertEqual(state.waypoints,[])
        self.assertEqual(list(state.path),[(1.,2.)])

    def test_map_identifier_conflict_and_staleness(self):
        records={"app_running_status":({"current_map":"room"},10.),"localizer_pose":({"map_id":"other"},10.)}
        self.assertIsNone(map_identifier(records,10.))
        records["localizer_pose"]=({"map_id":"room"},10.)
        self.assertEqual(map_identifier(records,10.),"room")
        self.assertIsNone(map_identifier(records,16.))

    def test_occupancy_origin_rotation_and_validation(self):
        data={"map_id":"room","width":2,"height":2,"resolution":.5,"origin":[3.,4.,math.pi/2],"data":[100,100,0,-1]}
        with tempfile.TemporaryDirectory() as d:
            p=Path(d)/"map.json"; p.write_text(json.dumps(data))
            layer=OccupancyMap.load(p)
            self.assertEqual(layer.map_id,"room")
            self.assertEqual(len(layer.runs),1)
            self.assertAlmostEqual(layer.runs[0][1][0],3.)
            self.assertAlmostEqual(layer.runs[0][1][1],5.)
            data["data"]=[100]
            p.write_text(json.dumps(data))
            with self.assertRaises(ValueError): OccupancyMap.load(p)

    def test_svg_draws_centered_icon(self):
        canvas=Mock()
        icon=AgvIcon()
        icon.draw(canvas,100,100,100.)
        self.assertGreater(canvas.create_polygon.call_count,0)
        self.assertGreater(canvas.create_oval.call_count,0)
        for call in canvas.create_oval.call_args_list:
            x1,y1,x2,y2=call.args
            self.assertGreater(x2,x1)
            self.assertGreater(y2,y1)

    def test_icon_width_length_follow_viewport_metric_scale(self):
        icon=AgvIcon()
        for scale in (15., 35., 100., 500.):
            for yaw in (0., .7, math.pi):
                view=Viewport((1.,2.,yaw),800,600,scale)
                cx,cy=view.screen(1.,2.)
                canvas=Mock()
                icon.draw(canvas,cx,cy,view.scale)
                rect=canvas.create_rectangle.call_args_list[0]
                self.assertEqual(rect.kwargs["tags"],("agv_chassis_extent",))
                x0,y0,x1,y1=rect.args
                self.assertAlmostEqual(x1-x0,.65*scale)
                self.assertAlmostEqual(y1-y0,.98*scale)
                self.assertAlmostEqual((x0+x1)/2,cx)
                self.assertAlmostEqual((y0+y1)/2,cy)
                self.assertAlmostEqual(math.dist(view.world(x0,cy),view.world(x1,cy)),.65)
                self.assertAlmostEqual(math.dist(view.world(cx,y0),view.world(cx,y1)),.98)
        with self.assertRaises(ValueError):
            icon.bounds(0,0,0)

    def test_dashboard_stale_unknown_and_reset(self):
        dash=Dashboard()
        dash.observe("status",{"fused_v":.03},10.)
        self.assertEqual(dash.value("status","fused_v",10.5),.03)
        self.assertIsNone(dash.value("status","fused_w",10.5))
        self.assertIsNone(dash.value("status","fused_v",13.))
        dash.observe("status",{"fused_v":0.},13.)
        self.assertEqual(dash.value("status","fused_v",13.),0.)
        dash.reset()
        self.assertIsNone(dash.value("status","fused_v",13.))

    def test_connect_toggles_telemetry_only(self):
        app=SimpleNamespace(real_session=Mock(busy=False),bench_dialog=None,ros_reader=None,client=None,nng_reader=None,connect_nng=Mock(),disconnect_nng=Mock(),connect_ros=Mock(),connect=Mock(),clear_input=Mock(),real_verified=Mock(),disconnect_ros=Mock(),disconnect=Mock())
        App.toggle_connection(app)
        app.connect_ros.assert_called_once(); app.connect.assert_called_once(); app.connect_nng.assert_called_once()
        app.real_session.start.assert_not_called()
        app.ros_reader=object()
        App.toggle_connection(app)
        app.disconnect_ros.assert_called_once(); app.disconnect.assert_called_once(); app.disconnect_nng.assert_called_once()
        app.real_session.start.assert_not_called()
