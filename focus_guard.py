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
