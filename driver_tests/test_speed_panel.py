import ast
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest.mock import Mock
from main_bench import MainBenchSession
from bench_pulse import message


def get_methods():
    tree=ast.parse(Path(__file__).resolve().parents[1].joinpath("kuka_joystick.py").read_text(encoding="utf-8"))
    names={"bench_speed_locked","change_bench_speed","refresh_bench_speed_controls"}
    methods=[n for n in ast.walk(tree) if isinstance(n,ast.FunctionDef) and n.name in names]
    scope={}
    exec(compile(ast.Module(body=methods,type_ignores=[]),"<methods>","exec"),scope)
    return scope


class SpeedPanelTests(unittest.TestCase):
    def setUp(self):
        self.methods=get_methods()
        self.app=SimpleNamespace(real_session=MainBenchSession(),combined_armed=False,
            control_mode=Mock(),bench_dialog=None,real_verified=Mock(),real_status=Mock(),
            bench_speed_vars=[Mock(),Mock()],bench_speed_text=[Mock(),Mock()],
            bench_speed_sliders=[Mock(),Mock()],bench_speed_state=None)
        self.app.control_mode.get.return_value="Real bench"
        self.app.bench_speed_locked=lambda:self.methods["bench_speed_locked"](self.app)

    def test_default_is_minimum_in_new_chassis_session(self):
        from unittest.mock import patch
        session=MainBenchSession()
        self.assertEqual(session.speeds,(.01,.01))
        with patch("main_bench.threading.Thread") as thread:
            self.assertTrue(session.start(Mock(is_ready=Mock(return_value=True))))
            self.assertEqual(thread.call_args.kwargs["args"][-1],(.01,.01))

    def test_select_independent_bench_speeds(self):
        update=self.methods["change_bench_speed"]
        update(self.app,0,"0.02")
        update(self.app,1,"0.025")
        self.assertEqual(self.app.real_session.speeds,(.02,.025))
        self.assertEqual(message(SimpleNamespace,"forward",self.app.real_session.speeds).max_vx,.02)
        self.assertEqual(message(SimpleNamespace,"turn",self.app.real_session.speeds).max_wx,.025)
        self.app.real_verified.set.assert_called_with(False)

    def test_linear_maximum_preserves_angular_limit(self):
        update=self.methods["change_bench_speed"]
        for mode in ("Real bench", "Real all"):
            with self.subTest(mode=mode):
                self.setUp()
                update=self.methods["change_bench_speed"]
                self.app.control_mode.get.return_value=mode
                update(self.app,0,"1.8")
                update(self.app,1,"1.048")
                self.assertEqual(self.app.real_session.speeds,(1.8,.01))
                self.app.real_verified.set.assert_called_once_with(False)

    def test_angular_maximum_preserves_linear_setting(self):
        for mode in ("Real bench", "Real all"):
            with self.subTest(mode=mode):
                self.setUp()
                update=self.methods["change_bench_speed"]
                self.app.control_mode.get.return_value=mode
                update(self.app,1,"1.047")
                self.assertEqual(self.app.real_session.speeds,(.01,1.047))
                self.app.real_verified.set.assert_called_once_with(False)

    def test_no_changes_when_armed_busy_or_wrong_axis(self):
        update=self.methods["change_bench_speed"]
        for condition in ("busy","armed","tray"):
            self.app.real_session.busy=condition=="busy"
            self.app.combined_armed=condition=="armed"
            self.app.control_mode.get.return_value="Real tray" if condition=="tray" else "Real bench"
            update(self.app,0,"1.8")
            update(self.app,1,"1.047")
            self.assertEqual(self.app.real_session.speeds,(.01,.01))

    def test_reject_out_of_range(self):
        for value in ("0","1.801","nan","inf","invalid"):
            self.methods["change_bench_speed"](self.app,0,value)
            self.assertEqual(self.app.real_session.speeds,(.01,.01))

    def test_reject_invalid_angular_values(self):
        for value in ("0","1.048","nan","inf","invalid"):
            self.methods["change_bench_speed"](self.app,1,value)
            self.assertEqual(self.app.real_session.speeds,(.01,.01))

    def test_controls_disable_while_busy(self):
        refresh=self.methods["refresh_bench_speed_controls"]
        refresh(self.app)
        self.app.bench_speed_sliders[0].configure.assert_called_with(state="normal")
        self.app.real_session.busy=True
        refresh(self.app)
        self.app.bench_speed_sliders[0].configure.assert_called_with(state="disabled")


if __name__=="__main__":
    unittest.main()
