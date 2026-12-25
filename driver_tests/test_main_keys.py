import ast
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch
from main_keys import combined_action, PHYSICAL_KEYS
from focus_guard import physical_hold_state

class MainKeysTests(unittest.TestCase):
    def test_wire_and_axis_mapping(self):
        for key,wire in (("W","W"),("A","A"),("S","S"),("D","D"),("Q","A"),("E","D")):
            self.assertEqual(combined_action(key),("combined_chassis",wire))
        self.assertEqual(combined_action("LEFT"),("tray_hold","Q"))
        self.assertEqual(combined_action("RIGHT"),("tray_hold","E"))
        self.assertEqual(combined_action("UP"),("lift_cycle","UP"))
        self.assertEqual(combined_action("DOWN"),("lift_cycle","DOWN"))
        self.assertEqual(combined_action("X"),(None,None))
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

if __name__=="__main__": unittest.main()
