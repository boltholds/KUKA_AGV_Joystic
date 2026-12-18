import queue
import time
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch
from main_bench import MainBenchSession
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

    def test_expired_input_cannot_revive(self):
        s=MainBenchSession(); s.busy=True; s.ready_until=time.monotonic()+10
        self.assertTrue(s.begin('A',True))
        s.held.at-=1; s.refresh(True)
        self.assertIsNone(s.held.current()); self.assertIsNone(s.active_key)
        self.assertFalse(s.begin('A',True))

    def test_start_reuses_held_transport_only(self):
        s=MainBenchSession()
        with patch('main_bench.threading.Thread') as thread:
            self.assertTrue(s.start('host','user','secret','/ns'))
            args=thread.call_args.kwargs['args']
            self.assertEqual(args[:5],('host','user','secret','/ns','held'))
            thread.return_value.start.assert_called_once()
            self.assertFalse(s.start('host','user','secret','/ns'))

class MainPadRouteTests(unittest.TestCase):
    def test_simulation_mouse_does_not_dispatch(self):
        app=SimpleNamespace(real_mode=lambda:False,drag=True,xy=None,real_session=Mock())
        App.move(app,SimpleNamespace(x=135,y=40))
        app.real_session.begin.assert_not_called()
        self.assertGreater(app.xy[1],0)

    def test_real_pad_routes_to_prepared_session(self):
        session=Mock(active_key=None); session.ready.return_value=True
        app=SimpleNamespace(real_mode=lambda:True,drag=True,real_session=session,real_verified=Mock())
        app.real_verified.get.return_value=True
        App.move(app,SimpleNamespace(x=135,y=40))
        session.begin.assert_called_once_with('W',True)

    def test_neutral_or_direction_change_drops_input(self):
        session=Mock(active_key='W')
        app=SimpleNamespace(real_mode=lambda:True,drag=True,real_session=session,clear_input=Mock())
        App.move(app,SimpleNamespace(x=135,y=125))
        app.clear_input.assert_called_once(); session.begin.assert_not_called()

    def test_real_key_release_stops(self):
        app=SimpleNamespace(real_mode=lambda:True,real_pressed={'w'},real_mouse=False,
            real_session=Mock(active_key='W'),clear_input=Mock())
        App.keyup(app,SimpleNamespace(keysym='w'))
        app.clear_input.assert_called_once()
