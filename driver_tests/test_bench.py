import unittest
from types import SimpleNamespace
from bench_pulse import permit, message
from bench_desktop import command

class BenchTests(unittest.TestCase):
    def setUp(self):
        self.status = SimpleNamespace(mode=2,motor_enabled=True,amr_ready=True,amr_readytomove=True,
            amr_pause=False,sleeping=False,amr_lowpower=False,amr_offlinestate=False,emergency_on=False,
            obstaclestate_on=False,touch_edge_on=0,error_type=0,error_code=0,cs_isconnection=0,
            left_speed=0.,right_speed=0.,left_cmd_speed=0.,right_cmd_speed=0.,motion_state=0)
        self.battery = SimpleNamespace(charge_status=0,charge_station_status=0,error_code=0,voltage=49.,percentage=39.)
    def check(self, **kw):
        args=dict(status=self.status,battery=self.battery,status_age=.1,battery_age=1,publishers=1,subscribers=1)
        args.update(kw)
        return permit(**args)
    def test_preflight_valid(self):
        self.assertIsNone(self.check())
    def test_fail_closed(self):
        for kw in ({'status':None},{'battery':None},{'status_age':.51},{'battery_age':9},{'publishers':2},{'subscribers':0}):
            self.assertIsNotNone(self.check(**kw))
        for field in ('emergency_on','amr_pause','obstaclestate_on','amr_lowpower'):
            setattr(self.status,field,True)
            self.assertIsNotNone(self.check())
            setattr(self.status,field,False)
        self.battery.voltage=9.
        self.assertIsNotNone(self.check())
    def test_wheels_must_rest(self):
        self.status.left_cmd_speed=.01
        self.assertIsNotNone(self.check())
        self.assertIsNone(self.check(idle=False))
        self.status.left_cmd_speed=float('nan')
        self.assertIsNotNone(self.check(idle=False))
    def test_fixed_messages(self):
        for direction, expected in [('forward',(.03,0.)),('turn',(0.,.03)),(None,(0.,0.))]:
            m=message(SimpleNamespace,direction)
            self.assertEqual((m.max_vx,m.max_wx),expected)
            self.assertEqual((m.delay_ms,m.remoter_mode,m.remoter_angle),(100,0,0))
        with self.assertRaises(KeyError):
            message(SimpleNamespace,'fast')
    def test_remote_command_validation(self):
        self.assertIn('docker exec -i ros2runtime',command('/test','forward'))
        with self.assertRaises(ValueError):
            command('/test;bad','forward')
        with self.assertRaises(ValueError):
            command('/test','unsafe')

class BenchRunTests(unittest.TestCase):
    def run_mock(self, confirm='GO', fail_publish=False):
        import io
        import sys
        import types
        from unittest.mock import patch
        from contextlib import redirect_stdout
        import bench_pulse
        sample = BenchTests(); sample.setUp()
        clock = [0.]
        frames = []
        class Node:
            def create_publisher(self, cls, topic, depth):
                return self
            def create_subscription(self, cls, topic, cb, depth):
                if topic.endswith('/status'):
                    self.status_cb = cb
                else:
                    self.battery_cb = cb
            def get_subscription_count(self): return 1
            def count_publishers(self, topic): return 1
            def publish(self, msg):
                frames.append((msg.max_vx,msg.max_wx))
                if fail_publish and (msg.max_vx or msg.max_wx):
                    raise RuntimeError('mock publish failure')
            def destroy_node(self): pass
        n = Node()
        def spin(*args, **kwargs):
            clock[0] += .02
            n.status_cb(sample.status)
            n.battery_cb(sample.battery)
        ros = types.ModuleType('rclpy')
        ros.init=lambda **kw:None; ros.shutdown=lambda:None
        ros.create_node=lambda name:n; ros.ok=lambda:True; ros.spin_once=spin
        msg=types.ModuleType('nav_interfaces.msg')
        msg.RemoteControl=msg.RobotStatus=msg.BatteryInfo=SimpleNamespace
        nav=types.ModuleType('nav_interfaces'); nav.msg=msg
        with patch.dict(sys.modules,{'rclpy':ros,'nav_interfaces':nav,'nav_interfaces.msg':msg}), \
             patch.dict('os.environ',{'ROS_DOMAIN_ID':'42'}), \
             patch.object(bench_pulse.time,'monotonic',lambda:clock[0]), \
             patch.object(bench_pulse.time,'sleep',lambda dt:None), \
             patch.object(bench_pulse.select,'select',lambda *args:([True] if confirm is not None else [],[],[])), \
             patch.object(sys,'stdin',io.StringIO('' if confirm in (None,'EOF') else confirm+'\n')), redirect_stdout(io.StringIO()):
            if confirm != 'GO' or fail_publish:
                expected = 'Confirmation expired' if confirm is None else 'Control input closed' if confirm == 'EOF' else 'Unexpected confirmation' if confirm != 'GO' else 'mock publish failure'
                with self.assertRaisesRegex(RuntimeError, expected): bench_pulse.run('/test','forward')
            else:
                self.assertEqual(bench_pulse.run('/test','forward'),0)
        return frames
    def test_exact_pulse_and_zeros(self):
        self.assertEqual(self.run_mock(),[(.03,0.)]+[(0.,0.)]*5)
    def test_no_motion_without_confirmation(self):
        self.assertEqual(self.run_mock('NO'),[])
    def test_timeout_and_eof_never_move(self):
        self.assertEqual(self.run_mock(None),[])
        self.assertEqual(self.run_mock('EOF'),[])
    def test_zero_on_publish_exception(self):
        self.assertEqual(self.run_mock(fail_publish=True),[(.03,0.)]+[(0.,0.)]*5)
