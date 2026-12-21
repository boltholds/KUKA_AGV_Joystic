"""Modal native mapping panel. Blocking work stays in a separate worker."""
import queue
import threading
import tkinter as tk
from tkinter import ttk, messagebox, filedialog

from mapping_client import request, unpack_files, save_files, pgm_preview
from mapping_service_bridge import validate


class MappingDialog:
    def __init__(self, app, reader):
        self.app, self.reader = app, reader
        self.busy = False
        self.events = queue.Queue(maxsize=1)
        self.window = tk.Toplevel(app.root)
        self.window.title("KUKA | Mapping")
        self.window.transient(app.root)
        self.window.grab_set()
        self.window.protocol("WM_DELETE_WINDOW", self.close)
        body = ttk.Frame(self.window, padding=16)
        body.pack(fill="both", expand=True)
        self.name = tk.StringVar(value="TechVill_Lab_01")
        self.app_id = tk.StringVar(value="1")
        self.map_id = tk.StringVar(value="1")
        self.fields = []
        for label, variable in (("Map name", self.name), ("App ID", self.app_id), ("Map ID", self.map_id)):
            row = ttk.Frame(body)
            row.pack(fill="x", pady=3)
            ttk.Label(row, text=label, width=14).pack(side="left")
            entry = ttk.Entry(row, textvariable=variable, width=30)
            entry.pack(side="left", fill="x", expand=True)
            self.fields.append(entry)
        ttk.Label(body, text="Existing session: confirm the original name and IDs. "
                  "Use a new name for a new map.", wraplength=480).pack(anchor="w", pady=5)
        self.status = tk.StringVar(value="Waiting for status")
        self.result = tk.StringVar(value="Mapping commands do not request chassis movement.")
        ttk.Label(body, textvariable=self.status, wraplength=480).pack(anchor="w", pady=8)
        self.buttons = []
        first = ttk.Frame(body)
        first.pack(fill="x", pady=3)
        second = ttk.Frame(body)
        second.pack(fill="x", pady=3)
        for parent, action, title in ((first,"status","Refresh status"),(first,"start","Start Mapping"),
                                      (first,"stop","Stop Mapping"),(second,"generate","Generate Map"),
                                      (second,"export","Save Map…")):
            button = ttk.Button(parent, text=title, command=lambda a=action:self.submit(a))
            button.pack(side="left", padx=3)
            self.buttons.append(button)
        ttk.Button(second, text="Close", command=self.close).pack(side="right")
        ttk.Label(body,textvariable=self.result,wraplength=480).pack(anchor="w",pady=8)
        self.image_label = ttk.Label(body)
        self.image_label.pack()
        self.image = None
        self.window.after(80,self.poll)
        self.submit("status")

    def identity(self):
        identity = (self.name.get().strip(), int(self.app_id.get()), int(self.map_id.get()))
        validate(*identity)
        return identity

    def close(self):
        if self.busy:
            self.result.set("Wait for the current request. Closing would not undo an accepted command.")
            return
        self.window.destroy()

    def set_busy(self, busy):
        self.busy = busy
        for widget in self.fields + self.buttons:
            widget.configure(state="disabled" if busy else "normal")

    def submit(self, action):
        if self.busy:
            return
        try:
            identity = self.identity()
            if self.app.connected_reader() is not self.reader:
                raise RuntimeError("ROS connection changed; close and reconnect")
            if self.app.real_session.busy:
                raise RuntimeError("Finish the bench operation first")
            if action == "generate" and self.app.mapping_stopped != (self.reader, identity):
                raise RuntimeError("First obtain an accepted Stop Mapping for these exact IDs in this SSH session")
        except (ValueError, RuntimeError) as exc:
            self.result.set(str(exc))
            return
        if action in ("start", "stop", "generate"):
            verb = {"start":"Start native map recording", "stop":"Stop the existing mapping session",
                    "generate":"Generate native map files (may write robot map files)"}[action]
            if not messagebox.askokcancel("Confirm mapping operation",
                    f"{verb}?\n\nMap: {identity[0]}\nApp ID: {identity[1]}\nMap ID: {identity[2]}\n\n"
                    "Confirm the robot is stationary, this is the intended session, the current map is backed up, "
                    "and no other controller is changing mapping state. No map will be activated.",
                    parent=self.window):
                return
            # Recheck after the modal confirmation.
            if self.app.connected_reader() is not self.reader or self.app.real_session.busy:
                self.result.set("Connection or bench state changed; request not sent.")
                return
            if action in ("start", "stop", "generate"):
                self.app.mapping_stopped = None
        self.app.clear_input()
        self.app.real_verified.set(False)
        self.set_busy(True)
        self.result.set("Request in progress…")

        def worker():
            try:
                reply = request(self.reader, action, identity)
                if action == "export" and reply.get("ok"):
                    reply = {"ok": True, "files": unpack_files(identity[0], reply)}
            except Exception as exc:
                reply = {"ok": False, "error": str(exc)}
            self.events.put((action, identity, reply))

        threading.Thread(target=worker, daemon=True, name="mapping-service").start()

    def poll(self):
        try:
            action, identity, reply = self.events.get_nowait()
        except queue.Empty:
            self.window.after(80,self.poll)
            return
        self.set_busy(False)
        state = reply.get("status")
        if isinstance(state,dict):
            self.status.set(f"Module status: {state.get('module_status')}  |  App ID: {state.get('app_id')}\n"
                            f"Progress (raw): {state.get('progress')}  |  Error: {state.get('error_info') or '—'}")
        elif action != "export":
            self.status.set("Module status not confirmed — Refresh status")
        if action == "stop" and reply.get("accepted") is True:
            self.app.mapping_stopped = (self.reader, identity)
        if not reply.get("ok"):
            self.result.set(reply.get("error","Request rejected by OEM service") +
                            "\nRefresh status before another operation.")
        elif action == "export":
            self.show_export(identity, reply["files"])
        else:
            existing = reply.get("existing",[])
            self.result.set(("Request accepted; completion is not implied. " if action != "status" else "Status received. ")
                            + ("Files: " + ", ".join(existing) if existing else "No named map files reported.")
                            + ("\nStatus query failed: " + reply["status_error"] if reply.get("status_error") else ""))
        self.window.after(80,self.poll)

    def show_export(self, identity, files):
        self.result.set("Read native files: " + ", ".join(files))
        pgm = files.get(identity[0]+".pgm")
        self.image_label.config(image="", text="")
        self.image = None
        if pgm:
            try:
                self.image = tk.PhotoImage(master=self.window, data=pgm_preview(pgm), format="PPM")
                self.image_label.configure(image=self.image, text="Saved native raster — unregistered", compound="top")
            except (ValueError, tk.TclError):
                self.image_label.configure(text="Native raster preview unavailable; files can still be saved.")
        path = filedialog.asksaveasfilename(parent=self.window, initialfile=identity[0]+".zip",
                                            defaultextension=".zip", filetypes=[("ZIP archive","*.zip")])
        if path:
            try:
                save_files(path, files)
                self.result.set("Saved native map archive: " + path)
            except OSError as exc:
                self.result.set("Save failed: " + str(exc))
