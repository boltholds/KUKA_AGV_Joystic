"""Offline KUKA PGM/YAML map preview; no robot/map registration."""
from dataclasses import dataclass
from pathlib import Path
import math
import re
import hashlib
import json
import tkinter as tk
from tkinter import ttk, filedialog, messagebox
from mapping_preview import grayscale_ppm

MAX_PIXELS = 4_000_000


def read_pgm(path):
    if path.stat().st_size > MAX_PIXELS + 4096:
        raise ValueError("PGM exceeds size limit")
    raw = path.read_bytes()
    # Read the ASCII header only; raster may start with whitespace or '#'.
    i = 0
    tokens = []
    for _ in range(4):
        while i < len(raw):
            if raw[i:i+1] in (b" ", b"\t", b"\r", b"\n"):
                i += 1
            elif raw[i:i+1] == b"#":
                j = raw.find(b"\n", i)
                if j < 0: raise ValueError("Invalid PGM comment")
                i = j+1
            else:
                break
        j = i
        while i < len(raw) and raw[i:i+1] not in (b" ", b"\t", b"\r", b"\n"):
            i += 1
        tokens.append(raw[j:i])
    if tokens[0] != b"P5" or tokens[3] != b"255":
        raise ValueError("Expected 8-bit binary PGM (P5)")
    w, h = int(tokens[1]), int(tokens[2])
    if not (0 < w <= 10000 and 0 < h <= 10000 and w*h <= MAX_PIXELS):
        raise ValueError("Invalid PGM dimensions")
    if i >= len(raw): raise ValueError("Missing raster separator")
    i += 2 if raw[i:i+2] == b"\r\n" else 1
    if len(raw)-i != w*h: raise ValueError("Invalid raster length")
    return w, h, raw[i:]


@dataclass(frozen=True)
class SavedMap:
    name: str
    width: int
    height: int
    resolution: float
    origin: tuple
    pixels: bytes

    @classmethod
    def load(cls, path):
        path = Path(path)
        if path.stat().st_size > 32768: raise ValueError("YAML too large")
        fields = {}
        # OEM flat YAML only; no custom tags, includes or arbitrary YAML evaluation.
        for line in path.read_text(encoding="utf-8-sig").splitlines():
            if not line.strip() or line.lstrip().startswith(("#","%","---")): continue
            key, sep, value = line.partition(":")
            if not sep or key.strip() in fields: raise ValueError("Invalid YAML")
            fields[key.strip()] = value.strip()
        for key in ("image","resolution","origin"):
            if key not in fields: raise ValueError("Missing " + key)
        name = fields["image"].strip("'\"").replace("\\","/").rsplit("/",1)[-1]
        if not re.fullmatch(r"[\w. -]+\.pgm", name, re.I):
            raise ValueError("Expected sibling PGM image")
        image = path.parent / name
        if image.resolve().parent != path.parent.resolve():
            raise ValueError("Image must be in same directory")
        w, h, pixels = read_pgm(image)
        resolution = float(fields["resolution"])
        origin = tuple(json.loads(fields["origin"]))
        if (not .001 <= resolution <= 10 or len(origin)!=3 or
            not all(type(v) in (float,int) and math.isfinite(v) and abs(v)<1e7 for v in origin)):
            raise ValueError("Invalid map metadata")
        if fields.get("negate","0") != "0": raise ValueError("Unsupported negate value")
        return cls(path.stem, w, h, resolution, origin, pixels)

    def coordinates(self, col, row):
        if not (0 <= col < self.width and 0 <= row < self.height):
            raise ValueError("Point outside image")
        x, y = (col+.5)*self.resolution, (self.height-row-.5)*self.resolution
        ox, oy, a = self.origin
        return ox+x*math.cos(a)-y*math.sin(a), oy+x*math.sin(a)+y*math.cos(a)

    def draft(self, points):
        return {"schema":"kuka-lab/saved-map-preview-v1", "draft":True,
                "registered":False, "map_name":self.name,
                "image_sha256":hashlib.sha256(self.pixels).hexdigest(),
                "resolution":self.resolution,"origin":self.origin,
                "waypoints":[{"pixel":[c,r],"image_local_xy":self.coordinates(c,r),
                              "pixel_value":self.pixels[r*self.width+c]} for c,r in points]}


class SavedMapDialog:
    def __init__(self, app, model):
        self.model, self.points = model, []
        self.window = tk.Toplevel(app.root)
        self.window.title("KUKA | Saved map — offline")
        self.window.geometry("900x700")
        self.window.transient(app.root)
        self.window.grab_set()
        ttk.Label(self.window, text=f"{model.name} · {model.width} × {model.height} · {model.resolution:g} m/px · not registered").pack(pady=5)
        self.canvas = tk.Canvas(self.window, bg="#111e29", highlightthickness=0)
        self.canvas.pack(fill="both", expand=True)
        self.canvas.bind("<Configure>", self.draw)
        self.canvas.bind("<Button-1>", self.click)
        bar = ttk.Frame(self.window)
        bar.pack(fill="x", padx=8,pady=8)
        for label, fn in (("Undo point",self.undo),("Clear",self.clear),("Export offline draft…",self.save),("Close",self.window.destroy)):
            ttk.Button(bar,text=label,command=fn).pack(side="left",padx=3)
        self.status = tk.StringVar(value="Click to mark draft points; no clearance checks or dispatch.")
        ttk.Label(self.window,textvariable=self.status).pack(pady=3)
        self.geometry = None

    def draw(self, event=None):
        w,h = max(1,self.canvas.winfo_width()),max(1,self.canvas.winfo_height())
        ppm, iw, ih = grayscale_ppm(self.model.pixels,self.model.width,self.model.height,min(w,1600),min(h,1200))
        self.photo = tk.PhotoImage(master=self.window,data=ppm,format="PPM")
        x,y = (w-iw)/2,(h-ih)/2
        self.geometry = x,y,iw,ih
        self.canvas.delete("all")
        self.canvas.create_image(x,y,image=self.photo,anchor="nw")
        pts = [(x+(c+.5)*iw/self.model.width, y+(r+.5)*ih/self.model.height) for c,r in self.points]
        if len(pts)>1:
            self.canvas.create_line(*[v for p in pts for v in p],fill="#f3b568",dash=(4,4),width=2)
        for i,(px,py) in enumerate(pts,1):
            self.canvas.create_oval(px-8,py-8,px+8,py+8,fill="#f3b568",outline="")
            self.canvas.create_text(px,py,text=str(i),fill="#111e29")

    def click(self,event):
        if not self.geometry or len(self.points)>=100: return
        x,y,w,h = self.geometry
        if not (x<=event.x<x+w and y<=event.y<y+h): return
        c,r=int((event.x-x)*self.model.width/w),int((event.y-y)*self.model.height/h)
        self.points.append((c,r))
        px,py = self.model.coordinates(c,r)
        self.status.set(f"Draft {len(self.points)}: x={px:.3f}, y={py:.3f} · pixel={self.model.pixels[r*self.model.width+c]} · unregistered")
        self.draw()

    def undo(self):
        if self.points: self.points.pop()
        self.status.set(f"{len(self.points)} draft points · unregistered")
        self.draw()

    def clear(self):
        self.points.clear()
        self.status.set("No draft points")
        self.draw()

    def save(self):
        if not self.points: return
        path = filedialog.asksaveasfilename(parent=self.window,defaultextension=".json",filetypes=[("Offline draft","*.json")])
        if path:
            try: Path(path).write_text(json.dumps(self.model.draft(self.points),indent=2),encoding="utf-8")
            except OSError as exc: messagebox.showerror("Export",str(exc),parent=self.window)
