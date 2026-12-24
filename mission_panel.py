"""VDA mission planning and adapter evidence, with no executable publication."""
import json
import time
from pathlib import Path
import tkinter as tk
from tkinter import ttk, filedialog, messagebox

from vda_mission import Visit, INTENTS, draft, load_draft, evidence_summary, telemetry_evidence


class MissionDialog:
    def __init__(self, app):
        self.app = app
        self.serial = app.serial.get().strip()
        self.visits = []
        self.window = tk.Toplevel(app.root)
        self.window.title("KUKA | VDA 5050 mission")
        self.window.geometry("900x650")
        self.window.minsize(720, 480)
        self.window.transient(app.root)
        self.window.grab_set()
        self.window.protocol("WM_DELETE_WINDOW", self.window.destroy)
        body = ttk.Frame(self.window, padding=12)
        body.pack(fill="both", expand=True)
        ttk.Label(body, text=f"Robot {self.serial} · local mission draft · no movement dispatch").pack(anchor="w")
        tabs = ttk.Notebook(body)
        tabs.pack(fill="both", expand=True, pady=8)
        route = ttk.Frame(tabs, padding=8)
        info = ttk.Frame(tabs, padding=8)
        tabs.add(route, text="Route & lift tasks")
        tabs.add(info, text="VDA connection & capabilities")
        bar = ttk.Frame(route)
        bar.pack(fill="x")
        ttk.Label(bar, text="ROS map ID").pack(side="left")
        self.map_id = tk.StringVar(value=app.map_state.map_id or "")
        ttk.Entry(bar, textvariable=self.map_id).pack(side="left", fill="x", expand=True, padx=6)
        ttk.Button(bar, text="Use map points", command=self.import_points).pack(side="left")
        ttk.Button(bar, text="Open draft…", command=self.open_file).pack(side="left", padx=4)
        self.table = ttk.Treeview(route, columns=("seq", "point", "x", "y", "intent"), show="headings", selectmode="browse")
        for col, title, width in (("seq", "Visit", 60), ("point", "Point", 100), ("x", "X (m)", 100),
                                  ("y", "Y (m)", 100), ("intent", "Task at point", 180)):
            self.table.heading(col, text=title)
            self.table.column(col, width=width, stretch=col=="intent")
        self.table.pack(fill="both", expand=True, pady=8)
        self.table.bind("<<TreeviewSelect>>", self.select)
        edit = ttk.Frame(route)
        edit.pack(fill="x")
        self.name, self.x, self.y, self.intent = [tk.StringVar() for _ in range(4)]
        self.intent.set(INTENTS[0])
        for i, (title, var) in enumerate((("Point", self.name), ("X (m)", self.x), ("Y (m)", self.y), ("Task", self.intent))):
            ttk.Label(edit, text=title).grid(row=0, column=i, sticky="w")
            widget = (ttk.Combobox(edit, textvariable=var, values=INTENTS, state="readonly", width=16)
                      if i == 3 else ttk.Entry(edit, textvariable=var, width=15))
            widget.grid(row=1, column=i, sticky="ew", padx=(0, 5))
            edit.columnconfigure(i, weight=1)
        buttons = ttk.Frame(route)
        buttons.pack(fill="x", pady=6)
        for title, cmd in (("Add", self.add), ("Update", self.update), ("Repeat transit", self.repeat),
                           ("Remove", self.remove), ("Earlier", lambda:self.move(-1)), ("Later", lambda:self.move(1))):
            ttk.Button(buttons, text=title, command=cmd).pack(side="left", padx=2)
        ttk.Label(route, text="Lift tasks are local intents. Repeat junctions to plan branch returns. "
                  "Coordinates/legs have not been checked for clearance.", wraplength=660).pack(anchor="w", pady=4)
        ttk.Button(route, text="Save mission draft…", command=self.save).pack(anchor="e")
        info_bar = ttk.Frame(info)
        info_bar.pack(fill="x")
        ttk.Button(info_bar, text="Refresh reports", command=self.refresh).pack(side="left")
        ttk.Button(info_bar, text="Export VDA reports…", command=self.export_evidence).pack(side="left", padx=6)
        self.text = tk.Text(info, wrap="word", height=12, state="disabled")
        self.text.pack(fill="both", expand=True, pady=8)
        ttk.Label(info, text="Reported capabilities only. No driver guesses a lift action or activates a map.",
                  wraplength=650).pack(anchor="w")
        ttk.Button(body, text="Close", command=self.window.destroy).pack(anchor="e")
        self.status = tk.StringVar(value="")
        ttk.Label(body, textvariable=self.status, wraplength=680).pack(anchor="w")
        self.refresh()

    def selected(self):
        items = self.table.selection()
        return int(items[0]) if items else None

    def redraw(self, index=None):
        self.table.delete(*self.table.get_children())
        for i, v in enumerate(self.visits):
            self.table.insert("", "end", iid=str(i), values=(i+1, v.name, f"{v.x:.4f}", f"{v.y:.4f}", v.intent))
        if index is not None and 0 <= index < len(self.visits):
            self.table.selection_set(str(index))
            self.table.see(str(index))

    def select(self, event=None):
        index = self.selected()
        if index is not None and index < len(self.visits):
            v = self.visits[index]
            for var, val in zip((self.name, self.x, self.y, self.intent), (v.name, v.x, v.y, v.intent)):
                var.set(val)

    def form(self):
        return Visit(self.name.get(), self.x.get(), self.y.get(), self.intent.get())

    def add(self):
        try:
            if len(self.visits) >= 100:
                raise ValueError("Max 100 visits")
            self.visits.append(self.form())
        except ValueError as exc:
            self.status.set(str(exc))
            return
        self.redraw(len(self.visits)-1)

    def update(self):
        i = self.selected()
        if i is not None:
            try:
                self.visits[i] = self.form()
            except ValueError as exc:
                self.status.set(str(exc))
                return
            self.redraw(i)

    def repeat(self):
        i = self.selected()
        if i is not None and len(self.visits) < 100:
            v = self.visits[i]
            self.visits.append(Visit(v.name, v.x, v.y))
            self.redraw(len(self.visits)-1)

    def remove(self):
        i = self.selected()
        if i is not None:
            del self.visits[i]
            self.redraw(min(i, len(self.visits)-1))

    def move(self, delta):
        i = self.selected()
        if i is not None and 0 <= i+delta < len(self.visits):
            self.visits[i], self.visits[i+delta] = self.visits[i+delta], self.visits[i]
            self.redraw(i+delta)

    def import_points(self):
        state = self.app.map_state
        if self.app.preview_visible or not state.live or not state.map_id or not state.waypoints:
            self.status.set("No live localized map points. SLAM preview cannot supply route coordinates.")
            return
        if self.visits and not messagebox.askyesno("Replace draft?", "Replace visits with current map points?", parent=self.window):
            return
        self.map_id.set(state.map_id)
        self.visits = [Visit(f"P{i+1}", x, y) for i, (x, y) in enumerate(state.waypoints)]
        self.redraw()
        self.status.set("Imported local map points; select each visit to assign its task.")

    def open_file(self):
        path = filedialog.askopenfilename(parent=self.window, filetypes=[("Mission JSON", "*.json")])
        if path:
            try:
                mid, visits = load_draft(path, self.serial)
                self.map_id.set(mid)
                self.visits = visits
                self.redraw()
                self.status.set("Opened local draft. Map registration remains unverified.")
            except (ValueError, OSError) as exc:
                self.status.set(str(exc))

    def save(self):
        try:
            obj = draft(self.serial, self.map_id.get(), self.visits)
        except ValueError as exc:
            self.status.set(str(exc))
            return
        self.write(obj, "mission-draft.json")

    def get_evidence(self):
        return telemetry_evidence(self.app.messages, self.serial, time.monotonic())

    def refresh(self):
        self.text.config(state="normal")
        self.text.delete("1.0", "end")
        self.text.insert("1.0", evidence_summary(self.get_evidence()))
        self.text.config(state="disabled")

    def export_evidence(self):
        self.write(self.get_evidence(), "vda-reports.json")

    def write(self, obj, name):
        path = filedialog.asksaveasfilename(parent=self.window, initialfile=name, defaultextension=".json",
                                          filetypes=[("JSON", "*.json")])
        if path:
            try:
                Path(path).write_text(json.dumps(obj, indent=2, ensure_ascii=False, allow_nan=False), encoding="utf-8")
                self.status.set(f"Saved {Path(path).name}")
            except (OSError, ValueError) as exc:
                self.status.set(str(exc))
