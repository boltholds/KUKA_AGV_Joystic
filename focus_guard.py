"""Tk focus lookup that treats Tcl-only widgets or destroyed windows as unfocused."""
import tkinter as tk


def safe_focus_get(widget):
    try:
        return widget.focus_get()
    except (KeyError, tk.TclError):
        # ttk.Combobox's popdown is created on the Tcl side and may not have
        # an entry in Tkinter's children registry (notably on Windows).
        # Unknown focus must never preserve motion input.
        return None


def continuous_supported():
    import sys
    return sys.platform == "win32"


def physical_hold_state(key, mouse=False):
    """Check actual button state on Windows as well as the separate Tk focus guard.

    Other platforms are not enabled for continuous hardware motion until their
    physical-input adapter is implemented. Failed checks never renew input.
    """
    if key not in ('W', 'A', 'S', 'D', 'Q', 'E', 'UP', 'DOWN', 'LEFT', 'RIGHT') or not continuous_supported():
        return None
    try:
        import ctypes
        # GetAsyncKeyState high bit is the current state, not the toggle bit.
        vk = (0x02 if ctypes.windll.user32.GetSystemMetrics(23) else 0x01) if mouse else ({"UP":0x26,"DOWN":0x28,"LEFT":0x25,"RIGHT":0x27}[key] if key in ("UP","DOWN","LEFT","RIGHT") else ord(key))
        return bool(ctypes.windll.user32.GetAsyncKeyState(vk) & 0x8000)
    except (AttributeError, OSError):
        return None


def physical_hold(key, mouse=False):
    return physical_hold_state(key,mouse) is True
