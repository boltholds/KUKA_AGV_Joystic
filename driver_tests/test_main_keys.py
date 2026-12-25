import ast
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch
from main_keys import combined_action, PHYSICAL_KEYS, KEY_ACTIONS, spin_intent, motion_key
from main_bench import axis_mode
from bench_pulse import message, confirmed_direction
from focus_guard import physical_hold_state

class MainKeysTests(unittest.TestCase):
    def test_windows_layout_independent_keys(self):
        for symbol,code,key in (("Cyrillic_shorti",81,"Q"),("Cyrillic_u",69,"E"),("q",81,"Q"),("e",69,"E"),("Left",37,"LEFT")):
            event=SimpleNamespace(keysym=symbol,keycode=code)
            self.assertEqual(motion_key(event,windows=True),key)
        self.assertEqual(motion_key(SimpleNamespace(keysym="Cyrillic_u",keycode=69),windows=False),"CYRILLIC_U")
        self.assertEqual(motion_key(SimpleNamespace(keysym="Escape",keycode=27),windows=True),"ESCAPE")

    def test_actual_key_handlers_normalize_press_and_release(self):
        tree=ast.parse(Path(__file__).resolve().parents[1].joinpath("kuka_joystick.py").read_text(encoding="utf-8"))
        methods=[n for n in ast.walk(tree) if isinstance(n,ast.FunctionDef) and n.name in ("keydown","keyup")]
        scope=dict(motion_key=motion_key,continuous_supported=lambda:True)
        exec(compile(ast.Module(body=methods,type_ignores=[]),"<handlers>","exec"),scope)
        pad=object()
        session=Mock()
        session.pending_key.return_value=None
        app=SimpleNamespace(real_mode=lambda:True,combined_mode=lambda:True,combined_armed=True,real_pressed=set(),
                            real_physical_key="Q",real_session=session,real_mouse=False,
                            combined_keydown=Mock(),release_real_input=Mock(),log_spin_key=Mock())
        event=SimpleNamespace(keysym="Cyrillic_shorti",keycode=81,widget=pad)
        scope["keydown"](app,event)
        app.combined_keydown.assert_called_once_with("Q",True,pad)
        self.assertEqual(app.real_pressed,{"q"})
        scope["keyup"](app,event)
        self.assertEqual(app.real_pressed,set())
        app.release_real_input.assert_called_once()

    def test_wire_and_axis_mapping(self):
        for key,wire in (("W","W"),("A","A"),("S","S"),("D","D"),("Q","A"),("E","D")):
            self.assertEqual(combined_action(key),("combined_chassis",wire))
        self.assertEqual(combined_action("LEFT"),("tray_hold","Q"))
        self.assertEqual(combined_action("RIGHT"),("tray_hold","E"))
        self.assertEqual(combined_action("UP"),("lift_cycle","UP"))
        self.assertEqual(combined_action("DOWN"),("lift_cycle","DOWN"))
        self.assertEqual(combined_action("X"),(None,None))
    def test_spin_intent_uses_pure_yaw_not_tray(self):
        for key, sign in (("Q", 1), ("E", -1)):
            action=KEY_ACTIONS[key]
            self.assertEqual(action.axis, "combined_chassis")
            self.assertEqual(axis_mode(action.wire), action.axis)
            direction=confirmed_direction(action.axis,"GO "+action.wire)
            command=message(SimpleNamespace,direction)
            self.assertEqual(command.max_vx,0.0)
            self.assertGreater(sign*command.max_wx,0.0)
            self.assertIsNotNone(spin_intent(key))
        for key in ("LEFT","RIGHT","UP","DOWN","W","A","S","D",None):
            self.assertIsNone(spin_intent(key))
            if key is not None:
                action=KEY_ACTIONS[key]
                self.assertEqual(axis_mode(action.wire),action.axis)

    def test_physical_arrow_codes(self):
        import ctypes
        fake=Mock(); fake.user32.GetAsyncKeyState.return_value=0x8000
        with patch("focus_guard.continuous_supported",return_value=True), patch.object(ctypes,"windll",fake,create=True):
            self.assertTrue(physical_hold_state("LEFT"))
            fake.user32.GetAsyncKeyState.assert_called_with(0x25)
            self.assertTrue(physical_hold_state("RIGHT"))
            fake.user32.GetAsyncKeyState.assert_called_with(0x27)
    def test_combined_actual_physical_guard(self):
        # Exercise the actual main UI handler without opening Tk or a connection.
        tree=ast.parse(Path(__file__).resolve().parents[1].joinpath("kuka_joystick.py").read_text())
        method=next(n for n in ast.walk(tree) if isinstance(n,ast.FunctionDef) and n.name=="combined_keydown")
        pad=object(); held={"LEFT"}
        scope=dict(combined_action=combined_action,PHYSICAL_KEYS=PHYSICAL_KEYS,
                   safe_focus_get=lambda _:pad,physical_hold=lambda k,_:k in held,
                   physical_hold_state=lambda k,_:k in held)
        exec(compile(ast.Module(body=[method],type_ignores=[]),"<handler>","exec"),scope)
        session=Mock(busy=True,mode="tray_hold")
        session.go.is_set.return_value=False
        session.ready.return_value=True; session.begin.return_value=True
        app=SimpleNamespace(pad=pad,root=object(),combined_armed=True,real_verified=Mock(),
                            real_session=session,real_physical_key=None)
        app.real_verified.get.return_value=True
        handler=scope["combined_keydown"]
        handler(app,"LEFT",True,pad)
        session.begin.assert_called_once_with("Q",True)
        self.assertEqual(app.real_physical_key,"LEFT")
        session.begin.reset_mock()
        held.add("Q")
        handler(app,"LEFT",True,pad)
        session.begin.assert_not_called()
        held.clear(); held.add("LEFT")
        app.real_verified.get.return_value=False
        handler(app,"LEFT",True,pad)
        session.begin.assert_not_called()
        app.real_verified.get.return_value=True
        session.mode="combined_chassis"
        for key,wire in (("Q","A"),("E","D")):
            held.clear(); held.add(key)
            session.begin.reset_mock()
            handler(app,key,True,pad)
            session.begin.assert_called_once_with(wire,True)
            self.assertEqual(app.real_physical_key,key)
            held.add("LEFT")
            session.begin.reset_mock()
            handler(app,key,True,pad)
            session.begin.assert_not_called()

if __name__=="__main__": unittest.main()
