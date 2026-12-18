import threading
import tkinter as tk
import unittest
from types import SimpleNamespace
from unittest.mock import Mock
from focus_guard import safe_focus_get
from kuka_joystick import App
from bench_desktop import BenchDialog

class FocusGuardTests(unittest.TestCase):
    def test_registered_focus_preserved(self):
        focus=object()
        self.assertIs(safe_focus_get(SimpleNamespace(focus_get=lambda:focus)),focus)

    def test_tcl_popdown_or_destroyed_window_unfocused(self):
        for exc in (KeyError('popdown'),tk.TclError('bad window path')):
            with self.subTest(exc=exc):
                self.assertIsNone(safe_focus_get(Mock(focus_get=Mock(side_effect=exc))))

    def test_main_focus_error_clears_input(self):
        app=SimpleNamespace(root=Mock(focus_get=Mock(side_effect=KeyError('popdown'))),
                            keys={'w'},drag=False,clear_input=Mock())
        App.check_focus(app)
        app.clear_input.assert_called_once()

    def test_bench_focus_error_stops_held_and_cancels_preparation(self):
        dialog=SimpleNamespace(busy=True,ready_until=1,session_mode='held',
            window=Mock(focus_get=Mock(side_effect=KeyError('popdown'))),keypad=object(),pad=object(),
            end_hold=Mock(),mouse_down=True,go=threading.Event(),cancel=threading.Event(),
            keyboard=Mock(),prompt=Mock())
        BenchDialog.focus_check(dialog)
        dialog.end_hold.assert_called_once()
        self.assertTrue(dialog.cancel.is_set())
        self.assertFalse(dialog.mouse_down)
        self.assertEqual(dialog.ready_until,0)

    def test_bench_focus_error_during_stream_drops_held_input(self):
        dialog=SimpleNamespace(busy=True,ready_until=1,session_mode='held',
            window=Mock(focus_get=Mock(side_effect=KeyError('popdown'))),keypad=object(),pad=object(),
            end_hold=Mock(),mouse_down=True,go=threading.Event(),cancel=threading.Event(),
            keyboard=Mock(),prompt=Mock())
        dialog.go.set()
        BenchDialog.focus_check(dialog)
        dialog.end_hold.assert_called_once()
        self.assertFalse(dialog.cancel.is_set()) # keep remote zero/result path open
