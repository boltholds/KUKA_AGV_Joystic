import threading
import tkinter as tk
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch
from focus_guard import safe_focus_get, physical_hold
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

    def test_physical_windows_hold_checks_high_bit(self):
        user=Mock()
        user.GetSystemMetrics.return_value=0
        with patch('focus_guard.continuous_supported',return_value=True), patch('ctypes.windll',SimpleNamespace(user32=user),create=True):
            user.GetAsyncKeyState.return_value=0x8000
            self.assertTrue(physical_hold('W'))
            user.GetAsyncKeyState.assert_called_with(ord('W'))
            self.assertTrue(physical_hold('A',True))
            user.GetAsyncKeyState.assert_called_with(0x01)
            user.GetAsyncKeyState.return_value=1
            self.assertFalse(physical_hold('W'))
            user.GetAsyncKeyState.side_effect=OSError()
            self.assertFalse(physical_hold('W'))

    def test_unsupported_platform_disallows_continuous_hold(self):
        with patch('focus_guard.continuous_supported',return_value=False):
            self.assertFalse(physical_hold('W'))
