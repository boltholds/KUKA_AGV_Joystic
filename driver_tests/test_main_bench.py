import queue
import time
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch
from main_bench import MainBenchSession, axis_mode, combined_completed
from kuka_joystick import App

class MainBenchSessionTests(unittest.TestCase):
    def test_denies_until_ready_and_explicit_allowed(self):
        s=MainBenchSession()
        self.assertFalse(s.begin('W',True))
        s.busy=True; s.ready_until=time.monotonic()+10
        self.assertFalse(s.begin('W',False))
        self.assertFalse(s.begin('bad',True))
        self.assertTrue(s.begin('W',True))
        self.assertEqual(s.intent.get_nowait(),'GO W')
        self.assertTrue(s.go.is_set())
        self.assertFalse(s.begin('D',True))
        s.stop()
        self.assertIsNone(s.held.current())
        self.assertFalse(s.cancel.is_set())

    def test_cancel_before_dispatch(self):
        s=MainBenchSession(); s.busy=True; s.ready_until=time.monotonic()+10
        s.stop(); self.assertTrue(s.cancel.is_set())
        self.assertFalse(s.begin('W',True))
        self.assertTrue(s.intent.empty())

    def test_poll_ready_done(self):
        s=MainBenchSession(); s.busy=True
        s.events.put(('ready',time.monotonic()+2))
        self.assertEqual(s.poll(),(True,False)); self.assertTrue(s.ready())
        s.events.put(('log','REST_REPORTED'))
        s.events.put(('done',None)); self.assertEqual(s.poll(),(False,True))
        self.assertFalse(s.busy); self.assertFalse(s.ready()); self.assertIn('REST_REPORTED',s.log)

    def test_remote_exit_does_not_hide_specific_error(self):
        s=MainBenchSession(); s.busy=True
        s.events.put(('log','CONTROL_ERROR: STOP NOT CONFIRMED: wheels or command not at rest'))
        s.events.put(('log','Traceback ...\nRuntimeError: generic error'))
        s.events.put(('log','Remote exit: 1'))
        s.events.put(('done',None))
        self.assertEqual(s.poll(),(False,True))
        self.assertIn('STOP NOT CONFIRMED: wheels or command not at rest',s.status)
        self.assertFalse(s.ready())

    def test_expired_input_cannot_revive(self):
        s=MainBenchSession(); s.busy=True; s.ready_until=time.monotonic()+10
        self.assertTrue(s.begin('A',True))
        s.held.at-=1; s.refresh(True)
        self.assertIsNone(s.held.current()); self.assertIsNone(s.active_key)
        self.assertFalse(s.begin('A',True))

    def test_normal_release_rearms_without_replaying_direction(self):
        s=MainBenchSession(); s.busy=True; s.ready_until=time.monotonic()+10
        self.assertTrue(s.begin('W',True))
        s.release()
        self.assertTrue(s.held.was_released())
        self.assertFalse(s.begin('D',True))
        for line in ('PULSE_ATTEMPTED forward; ZERO_SENT; operator released',
                     'REST_REPORTED — verify physically','Remote exit: 0'):
            s.events.put(('log',line))
        s.events.put(('done',None)); s.poll()
        self.assertTrue(s.rearmable)
        with patch('main_bench.threading.Thread'):
            self.assertTrue(s.start(Mock(is_ready=Mock(return_value=True)),rearm=True))
        self.assertTrue(s.intent.empty()); self.assertFalse(s.go.is_set())
        self.assertFalse(s.begin('D',True))
        s.events.put(('ready',time.monotonic()+10)); s.poll()
        self.assertTrue(s.begin('D',True))

    def test_no_rearm_on_timeout_or_fault_or_missing_rest(self):
        for normal,outcome,rest,exit_code in (
                (True,'input released / lease expired',True,0),
                (False,'operator released',True,0),
                (True,'operator released',False,0),
                (True,'operator released',True,1)):
            with self.subTest(normal=normal,outcome=outcome,rest=rest,exit_code=exit_code):
                s=MainBenchSession(); s.busy=True; s.ready_until=time.monotonic()+10
                s.begin('W',True)
                if normal: s.release()
                else: s.stop()
                s.events.put(('log','PULSE_ATTEMPTED forward; ZERO_SENT; '+outcome))
                if rest: s.events.put(('log','REST_REPORTED'))
                s.events.put(('log','Remote exit: '+str(exit_code)))
                s.events.put(('done',None)); s.poll()
                self.assertFalse(s.rearmable)
                self.assertFalse(s.start(Mock(is_ready=Mock(return_value=True)),rearm=True))

    def _switch_ready(self):
        s=MainBenchSession(); s.busy=True; s.ready_until=time.monotonic()+10
        s.begin('W',True)
        self.assertTrue(s.request_switch('D',True))
        self.assertIsNone(s.active_key)
        self.assertFalse(s.service_switch(True,True,True))
        for line in ('PULSE_ATTEMPTED forward; ZERO_SENT; operator released',
                     'REST_REPORTED','Remote exit: 0'):
            s.events.put(('log',line))
        s.events.put(('done',None)); s.poll()
        self.assertTrue(s.rearmable)
        with patch('main_bench.threading.Thread'):
            self.assertTrue(s.start(Mock(is_ready=Mock(return_value=True)),rearm=True))
        self.assertTrue(s.intent.empty())
        self.assertFalse(s.service_switch(True,True,True))
        s.events.put(('ready',time.monotonic()+5)); s.poll()
        return s

    def test_switch_uses_still_held_new_key_only_after_rest_and_ready(self):
        s=self._switch_ready()
        self.assertFalse(s.service_switch(True,True,False)) # both old and new held
        self.assertTrue(s.intent.empty())
        self.assertTrue(s.service_switch(True,True,True))
        self.assertEqual(s.intent.get_nowait(),'GO D')
        self.assertEqual(s.active_key,'D')

    def test_switch_release_focus_or_staleness_never_replays(self):
        for allowed,held,stale in ((True,False,False),(False,True,False),(True,True,True)):
            with self.subTest(allowed=allowed,held=held,stale=stale):
                s=self._switch_ready()
                if stale: s.pending.at-=1.
                self.assertFalse(s.service_switch(allowed,held,True))
                self.assertFalse(s.service_switch(True,True,True))
                self.assertTrue(s.intent.empty()); self.assertIsNone(s.active_key)

    def test_pending_switch_fault_cannot_rearm(self):
        s=MainBenchSession(); s.busy=True; s.ready_until=time.monotonic()+10
        s.begin('W',True); s.request_switch('A',True)
        s.events.put(('log','PULSE_ATTEMPTED forward; ZERO_SENT; input released / lease expired'))
        s.events.put(('log','REST_REPORTED'))
        s.events.put(('log','Remote exit: 0'))
        s.events.put(('done',None)); s.poll()
        self.assertFalse(s.rearmable)
        self.assertIsNone(s.pending_key())

    def test_pending_switch_expires_even_if_fresh(self):
        s=self._switch_ready()
        s.pending_until=time.monotonic()-1
        self.assertFalse(s.service_switch(True,True,True))
        self.assertTrue(s.intent.empty())

    def test_tray_mode_accepts_only_qe_and_never_switches(self):
        s=MainBenchSession()
        with patch('main_bench.threading.Thread') as thread:
            self.assertTrue(s.start(Mock(is_ready=Mock(return_value=True)),mode='tray_pulse'))
            self.assertEqual(thread.call_args.kwargs['args'][1],'tray_pulse')
        s.ready_until=time.monotonic()+2
        self.assertFalse(s.begin('W',True))
        self.assertTrue(s.begin('Q',True))
        self.assertEqual(s.intent.get_nowait(),'GO Q')
        self.assertFalse(s.request_switch('E',True))

    def test_lift_mode_accepts_one_arrow_only_and_never_rearms(self):
        s=MainBenchSession()
        with patch('main_bench.threading.Thread'):
            self.assertTrue(s.start(Mock(is_ready=Mock(return_value=True)),mode='lift_cycle'))
        s.ready_until=time.monotonic()+2
        self.assertFalse(s.begin('Q',True))
        self.assertTrue(s.begin('UP',True))
        self.assertEqual(s.intent.get_nowait(),'GO UP')
        self.assertFalse(s.begin('DOWN',True))
        self.assertFalse(s.request_switch('DOWN',True))
        s.release()
        self.assertIn('does not cancel',s.status)
        self.assertFalse(s.begin('UP',True))
        s.events.put(('log','REST_REPORTED'))
        s.events.put(('log','Remote exit: 0'))
        s.events.put(('done',None)); s.poll()
        self.assertFalse(s.rearmable)

    def test_combined_route_and_completion_requires_confirmed_rest(self):
        self.assertEqual([axis_mode(k) for k in ('W','Q','UP','DOWN','S','E','X')],
                         ['combined_chassis','tray_hold','lift_cycle','lift_cycle','combined_chassis','tray_hold',None])
        s=MainBenchSession(); s.mode='lift_cycle'; s.exit_code='0'
        self.assertFalse(combined_completed(s))
        s.rest_reported=True
        self.assertTrue(combined_completed(s))
        s.busy=True
        self.assertFalse(combined_completed(s))
        s.busy=False; s.error='uncertain'
        self.assertFalse(combined_completed(s))

    def test_tray_hold_one_direction_no_cross_axis_switch(self):
        s=MainBenchSession()
        with patch('main_bench.threading.Thread'):
            self.assertTrue(s.start(Mock(is_ready=Mock(return_value=True)),mode='tray_hold'))
        s.ready_until=time.monotonic()+2
        self.assertFalse(s.begin('W',True))
        self.assertTrue(s.begin('Q',True))
        self.assertFalse(s.begin('E',True))
        self.assertFalse(s.request_switch('W',True))
        self.assertEqual(s.intent.get_nowait(),'GO Q')

    def test_profile_is_frozen_during_session_and_isolated_from_tray(self):
        s=MainBenchSession()
        s.configure_speeds(.01,.02)
        reader=Mock(is_ready=Mock(return_value=True))
        with patch('main_bench.threading.Thread') as thread:
            self.assertTrue(s.start(reader))
            self.assertEqual(thread.call_args.kwargs['args'][-1],(.01,.02))
            with self.assertRaises(RuntimeError):
                s.configure_speeds(.02,.03)
        s.busy=False
        with patch('main_bench.threading.Thread') as thread:
            self.assertTrue(s.start(reader,mode='tray_hold'))
            self.assertEqual(thread.call_args.kwargs['args'][-1],(.03,.03))

    def test_start_reuses_continuous_transport_only(self):
        s=MainBenchSession()
        with patch('main_bench.threading.Thread') as thread:
            reader=Mock(is_ready=Mock(return_value=True))
            self.assertTrue(s.start(reader))
            args=thread.call_args.kwargs['args']
            self.assertEqual(args[:2],(reader,'continuous'))
            thread.return_value.start.assert_called_once()
            self.assertFalse(s.start(reader))

class MainPadRouteTests(unittest.TestCase):
    def test_simulation_mouse_does_not_dispatch(self):
        app=SimpleNamespace(real_mode=lambda:False,drag=True,xy=None,real_session=Mock())
        App.move(app,SimpleNamespace(x=135,y=40))
        app.real_session.begin.assert_not_called()
        self.assertGreater(app.xy[1],0)

    def test_real_pad_routes_to_prepared_session(self):
        session=Mock(active_key=None); session.ready.return_value=True
        pad=object()
        app=SimpleNamespace(real_mode=lambda:True,drag=True,real_session=session,real_verified=Mock(),pad=pad,root=Mock(focus_get=Mock(return_value=pad)))
        app.real_verified.get.return_value=True
        with patch("kuka_joystick.physical_hold",return_value=True):
            App.move(app,SimpleNamespace(x=135,y=40))
        session.begin.assert_called_once_with('W',True)

    def test_neutral_or_direction_change_drops_input(self):
        session=Mock(active_key='W')
        app=SimpleNamespace(real_mode=lambda:True,drag=True,real_session=session,release_real_input=Mock())
        App.move(app,SimpleNamespace(x=135,y=125))
        app.release_real_input.assert_called_once(); session.begin.assert_not_called()

    def test_real_key_release_stops(self):
        app=SimpleNamespace(real_mode=lambda:True,real_pressed={'w'},real_mouse=False,
            real_session=Mock(active_key='W'),release_real_input=Mock())
        App.keyup(app,SimpleNamespace(keysym='w'))
        app.release_real_input.assert_called_once()

    def test_prepare_uses_connected_reader_without_password(self):
        reader=Mock()
        session=Mock(busy=False); session.start.return_value=True
        app=SimpleNamespace(real_mode=lambda:True,tray_mode=lambda:False,real_verified=Mock(get=Mock(return_value=True)),real_session=session,
            bench_dialog=None,connected_reader=lambda:reader,clear_input=Mock(),view_mode=Mock(),control_select=Mock(),real_prepare=Mock(),real_status=Mock())
        with patch('kuka_joystick.simpledialog.askstring') as ask, patch('kuka_joystick.continuous_supported',return_value=True):
            App.prepare_real(app)
            ask.assert_not_called(); session.start.assert_called_once_with(reader)
    def test_prepare_refused_without_shared_connection(self):
        session=Mock(busy=False)
        app=SimpleNamespace(real_mode=lambda:True,tray_mode=lambda:False,real_verified=Mock(get=Mock(return_value=True)),real_session=session,bench_dialog=None,connected_reader=lambda:None,real_status=Mock())
        with patch("kuka_joystick.continuous_supported",return_value=True):
            App.prepare_real(app)
        session.start.assert_not_called()

    def test_combined_select_is_not_a_command_and_needs_fresh_ready_press(self):
        pad=Mock(); session=Mock(busy=False); session.start.return_value=True
        app=SimpleNamespace(pad=pad,root=Mock(),combined_armed=True,real_verified=Mock(get=Mock(return_value=True)),
            real_session=session,bench_dialog=None,connected_reader=Mock(return_value=Mock()),
            control_select=Mock(),real_prepare=Mock(),real_status=Mock(),release_real_input=Mock())
        with patch('kuka_joystick.safe_focus_get',return_value=pad), patch('kuka_joystick.physical_hold',return_value=True), patch('kuka_joystick.physical_hold_state',return_value=False):
            App.combined_keydown(app,'Q',True,pad)
            session.start.assert_called_once_with(app.connected_reader.return_value,mode='tray_hold')
            session.begin.assert_not_called()
            session.busy=True; session.mode='tray_hold'; session.go.is_set.return_value=False
            session.ready.return_value=True
            App.combined_keydown(app,'Q',False,pad)
            session.begin.assert_not_called()
            App.combined_keydown(app,'UP',True,pad)
            session.begin.assert_not_called()
            App.combined_keydown(app,'Q',True,pad)
            session.begin.assert_called_once_with('Q',True)
            session.go.is_set.return_value=True; session.mode='lift_cycle'; session.active_key='UP'
            App.combined_keydown(app,'W',True,pad)
            app.release_real_input.assert_not_called()
            self.assertEqual(session.begin.call_count,1)
