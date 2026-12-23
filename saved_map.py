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
from map_view import AGV_LENGTH_M, AGV_WIDTH_M
from exploration import plan_frontier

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


def reference_geometry(model, geometry, col, row, heading_deg):
    """Project a manually placed chassis in image coordinates, 0° = image up."""
    x,y,w,h = geometry
    if not (0 <= col < model.width and 0 <= row < model.height
            and w > 0 and h > 0 and math.isfinite(heading_deg)):
        raise ValueError("Invalid reference pose")
    sx,sy = w/(model.width*model.resolution),h/(model.height*model.resolution)
    cx,cy = x+(col+.5)*w/model.width,y+(row+.5)*h/model.height
    angle = math.radians(heading_deg)
    c,s = math.cos(angle),math.sin(angle)
    def project(right, forward):
        return cx+(right*c+forward*s)*sx,cy+(right*s-forward*c)*sy
    hw,hl = AGV_WIDTH_M/2,AGV_LENGTH_M/2
    corners = tuple(project(r,f) for r,f in ((-hw,hl),(hw,hl),(hw,-hl),(-hw,-hl)))
    return corners,(cx,cy),project(0,hl)


class SavedMapDialog:
    def __init__(self, app, model):
        self.model, self.points = model, []
        self.reference = None
        self.exploration = None
        self.reference_heading = 0
        self.place_reference = tk.BooleanVar(master=app.root,value=False)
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
        reference_bar=ttk.Frame(self.window)
        reference_bar.pack(fill="x",padx=8,pady=(0,4))
        ttk.Checkbutton(reference_bar,text="Place robot reference",variable=self.place_reference,
                        command=self.reference_mode).pack(side="left",padx=3)
        ttk.Button(reference_bar,text="Rotate −15°",command=lambda:self.rotate_reference(-15)).pack(side="left",padx=3)
        ttk.Button(reference_bar,text="Rotate +15°",command=lambda:self.rotate_reference(15)).pack(side="left",padx=3)
        ttk.Button(reference_bar,text="Hide robot",command=self.hide_reference).pack(side="left",padx=3)
        ttk.Label(reference_bar,text="980 × 650 mm · manual mockup").pack(side="left",padx=6)
        exploration_bar=ttk.Frame(self.window)
        exploration_bar.pack(fill="x",padx=8,pady=(0,4))
        ttk.Button(exploration_bar,text="Plan exploration (offline)",command=self.plan_exploration).pack(side="left",padx=3)
        ttk.Button(exploration_bar,text="Clear exploration",command=self.clear_exploration).pack(side="left",padx=3)
        ttk.Label(exploration_bar,text="Preview only · no dispatch").pack(side="left",padx=6)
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
        if self.exploration is not None and self.exploration.path:
            def project(p):
                return x+(p[0]+.5)*iw/self.model.width,y+(p[1]+.5)*ih/self.model.height
            path=[project(p) for p in self.exploration.path]
            if len(path)>1:
                self.canvas.create_line(*[v for p in path for v in p],fill="#78b8ff",width=2)
            gx,gy=path[-1]
            self.canvas.create_oval(gx-5,gy-5,gx+5,gy+5,outline="#78b8ff",width=2)
            fx,fy=project(self.exploration.frontier)
            self.canvas.create_rectangle(fx-4,fy-4,fx+4,fy+4,outline="#d7a1f9",width=2)
        if self.reference is not None:
            corners,center,front=reference_geometry(self.model,self.geometry,*self.reference,self.reference_heading)
            self.canvas.create_polygon(*[v for p in corners for v in p],fill="#364e60",
                               outline="#65d6b1",width=2)
            self.canvas.create_line(*center,*front,fill="#f3b568",width=2,arrow="last")
            # Label denotes a mockup, not the live robot.
            self.canvas.create_text(center[0],max(p[1] for p in corners)+10,
                                    text="REF",fill="#65d6b1",font=("Segoe UI",8,"bold"))
        scale=iw/(self.model.width*self.model.resolution)
        if iw>=scale+20 and ih>=35:
            ax,ay=x+10,y+ih-15
            self.canvas.create_line(ax,ay,ax+scale,ay,fill="#65d6b1",width=2)
            self.canvas.create_line(ax,ay-3,ax,ay+3,fill="#65d6b1")
            self.canvas.create_line(ax+scale,ay-3,ax+scale,ay+3,fill="#65d6b1")
            self.canvas.create_text(ax+scale/2,ay-7,anchor="s",text="1 m",fill="#65d6b1")
        pts = [(x+(c+.5)*iw/self.model.width, y+(r+.5)*ih/self.model.height) for c,r in self.points]
        if len(pts)>1:
            self.canvas.create_line(*[v for p in pts for v in p],fill="#f3b568",dash=(4,4),width=2)
        for i,(px,py) in enumerate(pts,1):
            self.canvas.create_oval(px-8,py-8,px+8,py+8,fill="#f3b568",outline="")
            self.canvas.create_text(px,py,text=str(i),fill="#111e29")

    def click(self,event):
        if not self.geometry: return
        x,y,w,h = self.geometry
        if not (x<=event.x<x+w and y<=event.y<y+h): return
        c,r=int((event.x-x)*self.model.width/w),int((event.y-y)*self.model.height/h)
        if self.place_reference.get():
            self.exploration=None
            self.reference=(c,r)
            self.place_reference.set(False)
            self.reference_status()
            self.draw()
            return
        if len(self.points)>=100: return
        self.points.append((c,r))
        px,py = self.model.coordinates(c,r)
        self.status.set(f"Draft {len(self.points)}: x={px:.3f}, y={py:.3f} · pixel={self.model.pixels[r*self.model.width+c]} · unregistered")
        self.draw()

    def reference_mode(self):
        self.status.set("Click to place manual robot reference (not actual localization)." if self.place_reference.get()
                        else "Click to mark draft points; no clearance checks or dispatch.")

    def reference_status(self):
        if self.reference is not None:
            self.status.set(f"Manual reference · 980 × 650 mm · {self.reference_heading}° from image up · not localized")

    def rotate_reference(self, delta):
        if self.reference is None:
            self.status.set("Place robot reference first.")
            return
        self.reference_heading=(self.reference_heading+delta)%360
        self.reference_status()
        self.draw()

    def plan_exploration(self):
        if self.reference is None:
            self.status.set("Place manual robot reference before offline planning.")
            return
        try:
            self.exploration=plan_frontier(self.model,self.reference)
        except ValueError as exc:
            self.exploration=None
            self.status.set(str(exc))
        else:
            plan=self.exploration
            length=max(0,len(plan.path)-1)*self.model.resolution
            self.status.set(f"{plan.status} · observed raster {plan.observed_percent:.1f}% · path {length:.2f} m")
        self.draw()

    def clear_exploration(self):
        self.exploration=None
        self.status.set("Exploration preview cleared.")
        self.draw()

    def hide_reference(self):
        self.exploration=None
        self.reference=None
        self.place_reference.set(False)
        self.status.set("Robot reference hidden. Click to mark draft points.")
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
