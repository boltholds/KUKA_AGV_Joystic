import unittest
from types import SimpleNamespace
from bench_pulse import permit, message, confirmed_direction, held_loop, await_hold, HOLD_LIMIT, tray_message, tray_permit, TrayHeightWindow, lift_guard, lift_request, auxiliary_rest, TRAY_HOLD_LIMIT, TRAY_HOLD_PERIOD, TRAY_HOLD_LEASE
from bench_desktop import command, KeyboardGate, HeldInput, pad_key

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
        for direction, expected in [('forward',(.03,0.)),('turn',(0.,.03)),('reverse',(-.03,0.)),('right',(0.,-.03)),(None,(0.,0.))]:
            m=message(SimpleNamespace,direction)
            self.assertEqual((m.max_vx,m.max_wx),expected)
            self.assertEqual((m.delay_ms,m.remoter_mode,m.remoter_angle),(100,0,0))
        with self.assertRaises(KeyError):
            message(SimpleNamespace,'fast')
    def test_reduced_chassis_profile_preserves_direction_and_stop(self):
        for direction, expected in [('forward',(.01,0.)),('reverse',(-.01,0.)),
                                    ('turn',(0.,.02)),('right',(0.,-.02)),(None,(0.,0.))]:
            m=message(SimpleNamespace,direction,(.01,.02))
            original=message(SimpleNamespace,direction)
            self.assertEqual((m.max_vx,m.max_wx),expected)
            self.assertEqual((m.max_acc,m.max_wx_acc,m.delay_ms),
                             (original.max_acc,original.max_wx_acc,original.delay_ms))
        for invalid in ((0.,.02),(1.801,.02),(.02,float('nan')), (.02,1.048),(.02,0.),(.02,float('inf')),(-.01,.02)):
            with self.assertRaises(ValueError):
                message(SimpleNamespace,'forward',invalid)
        with self.assertRaises(ValueError):
            command('/test','tray_hold',(.01,.02))
        self.assertIn('0.01',command('/test','continuous',(.01,.02)))

    def test_main_chassis_linear_limit(self):
        for mode in ('continuous', 'combined_chassis'):
            self.assertIn('1.8', command('/test', mode, (1.8, .03)))
        for mode in ('forward', 'turn', 'held', 'tray_hold', 'lift_cycle'):
            with self.assertRaises(ValueError):
                command('/test', mode, (1.8, .03))
        for direction, expected in [('forward', 1.8), ('reverse', -1.8), (None, 0.)]:
            m=message(SimpleNamespace,direction,(1.8,.03))
            original=message(SimpleNamespace,direction)
            self.assertEqual((m.max_vx,m.max_wx),(expected,0.))
            self.assertEqual((m.max_acc,m.max_wx_acc,m.delay_ms),
                             (original.max_acc,original.max_wx_acc,original.delay_ms))

    def test_main_chassis_angular_limit(self):
        for mode in ('continuous', 'combined_chassis'):
            self.assertIn('1.047', command('/test', mode, (1.8, 1.047)))
        for mode in ('forward', 'turn', 'held', 'tray_hold', 'lift_cycle'):
            with self.assertRaises(ValueError):
                command('/test', mode, (.03, 1.047))
        for direction, expected in [('turn', 1.047), ('right', -1.047), (None, 0.)]:
            m=message(SimpleNamespace,direction,(1.8,1.047))
            original=message(SimpleNamespace,direction)
            self.assertEqual((m.max_vx,m.max_wx),(0.,expected))
            self.assertEqual((m.max_acc,m.max_wx_acc,m.delay_ms),
                             (original.max_acc,original.max_wx_acc,original.delay_ms))

    def test_tray_single_frame_native_timeout_and_directions(self):
        for key,direction in (('Q',1),('E',0)):
            m=tray_message(SimpleNamespace,key)
            self.assertEqual((m.angular_vel,m.angular_acc,m.direction,m.delay_ms),(.03,.4,direction,50))
        with self.assertRaises(ValueError):
            tray_message(SimpleNamespace,'W')

    def test_tray_guard_checks_new_axes_and_existing_endpoints(self):
        self.status.tray_zero_confirm=True
        self.status.rotatelimit_on=False
        self.status.pod_angle=self.status.pod_height=0.
        self.status.lift_speed=self.status.lift_cmd_speed=0.
        args=(self.status,self.battery,.1,1,2,2)
        self.assertIsNone(tray_permit(*args))
        self.status.rotatelimit_on=True
        self.assertIsNotNone(tray_permit(*args))
        self.status.rotatelimit_on=False
        self.status.lift_speed=.01
        self.assertIsNotNone(tray_permit(*args,idle=False))
        self.status.lift_speed=0.
        self.assertIsNotNone(tray_permit(self.status,self.battery,.1,1,3,2))

    def test_tray_distinguishes_observed_encoder_noise_from_commands(self):
        self.status.tray_zero_confirm=True
        self.status.rotatelimit_on=False
        self.status.pod_angle=self.status.pod_height=0.
        self.status.lift_speed=self.status.lift_cmd_speed=0.
        self.status.left_speed=-.003000000026
        args=(self.status,self.battery,.1,1,2,2)
        self.assertIsNone(tray_permit(*args))
        # Existing chassis preflight remains unchanged.
        self.assertIsNotNone(self.check())
        self.status.left_cmd_speed=.002
        self.assertIn('left_cmd_speed',tray_permit(*args))
        self.status.left_cmd_speed=0.
        self.status.left_speed=.004
        self.assertIn('left_speed',tray_permit(*args))
        self.status.left_speed=0.
        self.status.motion_state=1
        self.assertIn('motion state',tray_permit(*args))

    def test_tray_height_window_needs_fresh_samples(self):
        window=TrayHeightWindow()
        self.assertFalse(window.observe(0.,0.))
        for _ in range(10):
            self.assertFalse(window.observe(0.,0.))
        self.assertFalse(window.observe(.0001,.5))
        self.assertTrue(window.observe(.0002,1.))
        self.assertFalse(window.unchanged(.001))
        self.assertFalse(window.observe(.001,1.5))
        self.assertFalse(window.observe(float('nan'),2.))
        self.assertFalse(window.unchanged(0.))

    def test_tray_lift_speed_limit_unchanged(self):
        self.status.tray_zero_confirm=True
        self.status.rotatelimit_on=False
        self.status.pod_angle=self.status.pod_height=0.
        self.status.lift_speed=-.002
        self.status.lift_cmd_speed=0.
        self.assertIn('lift_speed',tray_permit(self.status,self.battery,.1,1,2,2))

    def _lift_status(self):
        s=self.status
        s.tray_zero_confirm=True
        s.safety_plc_state=0
        s.task_status=0
        s.with_shelve_status=0
        s.agv_h=-1.5
        s.app_id=1
        s.last_app_id=2
        s.pod_height=s.pod_angle=s.lift_speed=s.lift_cmd_speed=0.
        return s

    def test_lift_guard_preserves_rest_and_health(self):
        s=self._lift_status()
        args=(s,self.battery,.1,1,True)
        self.assertIsNone(lift_guard(*args))
        s.lift_speed=.012
        self.assertIn('lift not at rest',lift_guard(*args))
        s.lift_speed=0.
        s.task_status=1
        self.assertIn('task not idle',lift_guard(*args))
        s.task_status=0
        s.emergency_on=True
        self.assertIn('emergency_on',lift_guard(*args))
        s.emergency_on=False
        self.assertIsNotNone(lift_guard(s,self.battery,.1,1,False))

    def test_lift_request_observed_native_fields_and_direction(self):
        s=self._lift_status()
        req=lift_request(SimpleNamespace,'UP',s,1234)
        self.assertEqual((req.cmd_type,req.operating_mode,req.safety_plc_case,req.lifting_height),(0,0,0,0))
        self.assertEqual((req.target_heading,req.time_stamp,req.enable_start_time),(-1.5,1234,False))
        self.assertNotIn(req.app_id,(0,s.app_id,s.last_app_id))
        with self.assertRaises(ValueError):
            lift_request(SimpleNamespace,'DOWN',s,1234)
        s.with_shelve_status=1
        self.assertEqual(lift_request(SimpleNamespace,'DOWN',s,1234).cmd_type,1)
        with self.assertRaises(ValueError):
            lift_request(SimpleNamespace,'UP',s,1234)

    def test_combined_chassis_rejects_lift_or_tray_motion(self):
        s=self._lift_status()
        self.assertIsNone(auxiliary_rest(s,(0.,0.)))
        s.lift_speed=.012
        self.assertIn('lift_speed',auxiliary_rest(s,(0.,0.)))
        s.lift_speed=0.
        s.pod_height=.001
        self.assertIn('height',auxiliary_rest(s,(0.,0.)))
        s.pod_height=0.
        s.pod_angle=.01
        self.assertIn('angle',auxiliary_rest(s,(0.,0.)))

    def test_tray_hold_requires_fresh_lease_and_stays_bounded(self):
        from unittest.mock import patch
        clock=[0.]
        frames=[]
        def spin(): clock[0]+=.005
        def renew(seq,key,end,spin,check,ok):
            self.assertEqual(key,'Q')
            self.assertLessEqual(end-clock[0],TRAY_HOLD_LEASE+1e-8)
            return True if seq<3 else 'released'
        with patch('bench_pulse.time.monotonic',side_effect=lambda:clock[0]):
            reason=held_loop('Q',frames.append,spin,lambda **kw:None,lambda:True,renew,
                             duration=TRAY_HOLD_LIMIT,period=TRAY_HOLD_PERIOD,lease_time=TRAY_HOLD_LEASE)
        self.assertEqual(reason,'operator released')
        self.assertEqual(frames,['Q']*3)

    def test_remote_command_validation(self):
        self.assertIn('docker exec -i ros2runtime',command('/test','forward'))
        with self.assertRaises(ValueError):
            command('/test;bad','forward')
        with self.assertRaises(ValueError):
            command('/test','unsafe')

class BenchRunTests(unittest.TestCase):
    def run_mock(self, confirm='GO', fail_publish=False, mode='forward', expected_error=None):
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
        original_loop=bench_pulse.held_loop
        def mock_held(*args, **kwargs):
            return original_loop(*args,renew=lambda *a:False,**kwargs)
        with patch.object(bench_pulse,'held_loop',mock_held), patch.dict(sys.modules,{'rclpy':ros,'nav_interfaces':nav,'nav_interfaces.msg':msg}), \
             patch.dict('os.environ',{'ROS_DOMAIN_ID':'42'}), \
             patch.object(bench_pulse.time,'monotonic',lambda:clock[0]), \
             patch.object(bench_pulse.time,'sleep',lambda dt:None), \
             patch.object(bench_pulse.select,'select',lambda *args:([True] if confirm is not None else [],[],[])), \
             patch.object(sys,'stdin',io.StringIO('' if confirm in (None,'EOF') else confirm+'\n')), redirect_stdout(io.StringIO()):
            if expected_error is None and (confirm in (None,'EOF','NO') or fail_publish):
                expected_error = 'Confirmation expired' if confirm is None else 'Control input closed' if confirm == 'EOF' else 'Unexpected confirmation' if confirm == 'NO' else 'mock publish failure'
            if expected_error:
                with self.assertRaisesRegex(RuntimeError, expected_error): bench_pulse.run('/test',mode)
            else:
                self.assertEqual(bench_pulse.run('/test',mode),0)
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

    def test_keyboard_all_directions_one_pulse(self):
        for key, expected in [('W',(.03,0.)),('S',(-.03,0.)),('A',(0.,.03)),('D',(0.,-.03))]:
            with self.subTest(key=key):
                self.assertEqual(self.run_mock('GO '+key,mode='keyboard'),[expected]+[(0.,0.)]*5)
    def test_held_release_runs_zero_cleanup(self):
        self.assertEqual(self.run_mock('GO W',mode='held'),[(.03,0.)]+[(0.,0.)]*5)
    def test_continuous_release_runs_zero_cleanup(self):
        self.assertEqual(self.run_mock('GO W',mode='continuous'),[(.03,0.)]+[(0.,0.)]*5)

    def test_keyboard_rejects_plain_go_and_multiple_keys(self):
        for token in ('GO','GO W A','GO X','GO w'):
            self.assertEqual(self.run_mock(token,mode='keyboard',expected_error='Unexpected confirmation'),[])
        self.assertEqual(self.run_mock('GO W',mode='forward',expected_error='Unexpected confirmation'),[])

class KeyboardGateTests(unittest.TestCase):
    def test_requires_fresh_space_then_direction(self):
        gate=KeyboardGate()
        gate.press('space'); gate.prepare()
        self.assertIsNone(gate.press('w'))
        gate.release('w'); gate.release('space')
        self.assertIsNone(gate.press('space'))
        self.assertEqual(gate.press('w'),'GO W')
        self.assertIsNone(gate.press('w'))
        gate.release('w'); self.assertIsNone(gate.press('d'))
    def test_no_direction_before_ready_or_after_invalidate(self):
        gate=KeyboardGate()
        gate.press('space'); self.assertIsNone(gate.press('a'))
        gate.release('a'); gate.release('space')
        gate.prepare(); gate.press('space'); gate.invalidate()
        self.assertIsNone(gate.press('a'))
    def test_preheld_direction_does_not_arm(self):
        gate=KeyboardGate(); gate.press('s'); gate.prepare(); gate.press('space')
        self.assertIsNone(gate.press('d'))
        gate.release('s'); gate.release('d'); gate.release('space'); gate.press('space')
        self.assertEqual(gate.press('d'),'GO D')

class HeldModeTests(unittest.TestCase):
    def test_pad_mapping_and_deadzone(self):
        for xy,key in [((100,100),None),((100,40),'W'),((40,100),'A'),((160,100),'D'),((100,160),'S'),((0,0),None)]:
            self.assertEqual(pad_key(*xy),key)

    def test_input_expiry_cannot_resurrect(self):
        from unittest.mock import patch
        clock=[0.]
        state=HeldInput()
        with patch('bench_desktop.time.monotonic',lambda:clock[0]):
            state.begin('W'); self.assertEqual(state.current(),'W')
            clock[0]=.1; state.refresh(); self.assertEqual(state.current(),'W')
            clock[0]=.3; self.assertIsNone(state.current()); state.refresh()
            self.assertIsNone(state.current())
            state.begin('D'); state.stop(); self.assertIsNone(state.current())

    def test_held_renewals_bounded(self):
        from unittest.mock import patch
        clock=[0.]; frames=[]; sequences=[]
        def spin(): clock[0]+=.01
        def renew(seq,direction,end,spin,check,ok):
            sequences.append(seq); return True
        with patch('bench_pulse.time.monotonic',lambda:clock[0]):
            held_loop('forward',lambda d:frames.append((clock[0],d)),spin,lambda **kw:None,lambda:True,renew)
        self.assertGreater(len(frames),2)
        self.assertTrue(all(t<HOLD_LIMIT and d=='forward' for t,d in frames))
        self.assertLessEqual(len(frames),22)
        self.assertEqual(sequences,list(range(1,len(sequences)+1)))

    def test_continuous_renewals_past_one_second_then_release(self):
        from unittest.mock import patch
        clock=[0.]; frames=[]
        def spin(): clock[0]+=.01
        def renew(seq,direction,end,spin,check,ok): return clock[0]<3.
        with patch('bench_pulse.time.monotonic',lambda:clock[0]):
            reason=held_loop('forward',lambda d:frames.append((clock[0],d)),spin,
                             lambda **kw:None,lambda:True,renew,duration=None)
        self.assertGreater(frames[-1][0],2.9)
        self.assertLessEqual(clock[0],3.1)
        self.assertIn('input released',reason)
        self.assertTrue(all(d=='forward' for _,d in frames))

    def test_continuous_renewals_past_55_seconds_then_release(self):
        from unittest.mock import patch
        clock=[0.]; frames=[]
        def spin(): clock[0]+=.01
        def renew(seq,direction,end,spin,check,ok):
            return True if clock[0]<65. else 'released'
        with patch('bench_pulse.time.monotonic',lambda:clock[0]):
            reason=held_loop('forward',lambda d:frames.append(clock[0]),spin,
                             lambda **kw:None,lambda:True,renew,duration=None)
        self.assertGreater(frames[-1],60.)
        self.assertEqual(reason,'operator released')

    def test_continuous_guard_change_after_one_second(self):
        from unittest.mock import patch
        clock=[0.]; frames=[]
        def spin(): clock[0]+=.01
        with patch('bench_pulse.time.monotonic',lambda:clock[0]):
            held_loop('forward',lambda d:frames.append(clock[0]),spin,
                      lambda **kw:'fault' if clock[0]>2 else None,
                      lambda:True,lambda *a:True,duration=None)
        self.assertGreater(frames[-1],1.)
        self.assertLessEqual(frames[-1],2.)

    def test_explicit_release_reported_separately_from_timeout(self):
        from unittest.mock import patch
        clock=[0.]; frames=[]
        def spin(): clock[0]+=.01
        with patch('bench_pulse.time.monotonic',lambda:clock[0]):
            reason=held_loop('forward',frames.append,spin,lambda **kw:None,
                             lambda:True,lambda *a:'released',duration=None)
        self.assertEqual(reason,'operator released')
        self.assertEqual(frames,['forward'])

    def test_stale_input_cannot_be_marked_explicit_release(self):
        from unittest.mock import patch
        clock=[0.]
        state=HeldInput()
        with patch('bench_desktop.time.monotonic',lambda:clock[0]):
            state.begin('W'); clock[0]=.2
            self.assertFalse(state.release())
            self.assertFalse(state.was_released())

    def test_hold_release_no_second_publish(self):
        from unittest.mock import patch
        clock=[0.]; frames=[]
        def spin(): clock[0]+=.01
        with patch('bench_pulse.time.monotonic',lambda:clock[0]):
            held_loop('forward',frames.append,spin,lambda **kw:None,lambda:True,lambda *a:False)
        self.assertEqual(frames,['forward'])

    def test_hold_guard_change_stops_renewal(self):
        from unittest.mock import patch
        clock=[0.]; frames=[]
        def spin(): clock[0]+=.01
        with patch('bench_pulse.time.monotonic',lambda:clock[0]):
            held_loop('forward',frames.append,spin,lambda **kw:'fault' if clock[0]>.02 else None,lambda:True,lambda *a:True)
        self.assertEqual(frames,['forward'])

    def test_challenge_rejects_stale_and_multiple_tokens(self):
        from unittest.mock import patch
        import io
        from contextlib import redirect_stdout
        for response,expected in [(b'HOLD 2 forward\n',True),(b'HOLD 1 forward\n',False),(b'STOP\n',False),(b'RELEASE\n','released'),(b'HOLD 2 forward\nHOLD 3 forward\n',False),(b'',False)]:
            with self.subTest(response=response), patch('bench_pulse.time.monotonic',return_value=0.), patch('bench_pulse.select.select',return_value=([True],[],[])), patch('bench_pulse.os.read',return_value=response), patch('bench_pulse.sys.stdin',SimpleNamespace(fileno=lambda:0)), redirect_stdout(io.StringIO()):
                self.assertEqual(await_hold(2,'forward',.12,lambda:None,lambda **kw:None,lambda:True),expected)

    def test_challenge_times_out_without_reply(self):
        from unittest.mock import patch
        import io
        from contextlib import redirect_stdout
        clock=[0.]
        def spin(): clock[0]+=.01
        with patch('bench_pulse.time.monotonic',lambda:clock[0]), patch('bench_pulse.select.select',return_value=([],[],[])), redirect_stdout(io.StringIO()):
            self.assertFalse(await_hold(1,'forward',.12,spin,lambda **kw:None,lambda:True))
        self.assertGreaterEqual(clock[0],.12)
