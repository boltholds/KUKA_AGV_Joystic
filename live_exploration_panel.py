"""Native raster preview: freeze, inspect registration hypothesis, plan locally."""
import time
import tkinter as tk
from tkinter import ttk
from live_exploration import capture_snapshot
from mapping_preview import grayscale_ppm

PLAN_STATUS = {
    "Offline candidate only": "Кандидат маршрута (предпросмотр)",
    "Reference footprint crosses blocked or unknown cells": "Габариты пересекают препятствие или неизвестную область",
    "No free/unknown boundary in the raster": "Нет границ свободной и неизвестной области",
    "No reachable frontier viewpoint in known free cells": "Нет достижимых фронтиров",
    "Reference already at the closest reachable viewpoint": "Опорная точка уже у ближайшего фронтира",
    "Raster too small for reference footprint": "Растр слишком мал для габаритов",
}


class LiveExplorationDialog:
    def __init__(self, parent, read_reader):
        self.window = tk.Toplevel(parent)
        self.window.title("KUKA | Штатный SLAM — планирование")
        self.window.geometry("900x760")
        self.window.minsize(630, 550)
        self.window.transient(parent)
        self.window.protocol("WM_DELETE_WINDOW", self.close)
        self.read_reader = read_reader
        self.snapshot = None
        self.reference = None
        self.path = ()
        self.frontier = None
        self.image = None
        self.bounds = None
        self.timer = None
        self.live = tk.StringVar()
        self.meta = tk.StringVar(value="Снимок не выбран")
        self.result = tk.StringVar(value="Ожидание матрицы")
        ttk.Label(self.window, text="Планирование на растре KUKA", font=("Segoe UI", 16, "bold")).pack(anchor="w", padx=12, pady=(12, 4))
        ttk.Label(self.window, textvariable=self.live, wraplength=850).pack(anchor="w", padx=12)
        bar = ttk.Frame(self.window)
        bar.pack(fill="x", padx=12, pady=8)
        self.capture_button = ttk.Button(bar, text="Зафиксировать кадр", command=self.capture)
        self.capture_button.pack(side="left")
        self.pose_button = ttk.Button(bar, text="Выбрать гипотезу позы", command=self.use_pose, state="disabled")
        self.pose_button.pack(side="left", padx=4)
        self.plan_button = ttk.Button(bar, text="Построить маршрут", command=self.plan, state="disabled")
        self.plan_button.pack(side="left")
        ttk.Button(bar, text="Закрыть", command=self.close).pack(side="right")
        ttk.Label(self.window, textvariable=self.meta, wraplength=850, justify="left").pack(fill="x", padx=12)
        self.canvas = tk.Canvas(self.window, bg="#15212c", highlightthickness=0)
        self.canvas.pack(fill="both", expand=True, padx=12, pady=8)
        self.canvas.bind("<Configure>", lambda _: self.render())
        self.canvas.bind("<Button-1>", self.click)
        ttk.Label(self.window, text="Клик: ручная опорная точка · крест: гипотеза позы · янтарный: маршрут / фронтир", wraplength=850).pack(anchor="w", padx=12)
        ttk.Label(self.window, textvariable=self.result, wraplength=850).pack(fill="x", padx=12, pady=4)
        ttk.Label(self.window, text="Только замороженный снимок. Привязка не подтверждена; координаты в пикселях. Команды роботу не отправляются.", wraplength=850).pack(fill="x", padx=12, pady=(0, 12))
        self.window.grab_set()
        self.refresh()

    def refresh(self):
        reader = self.read_reader()
        self.capture_button.configure(state="disabled")
        if reader is None:
            status = "NNG не подключён"
        else:
            now = time.monotonic()
            s = reader.status(now)
            status = f"NNG: {s['state']} · кадров {s['frames']} · кадров с растром {s['grid_frames']}"
            record = reader.grid_preview()
            if record and 0 <= now-record[1] <= 3:
                self.capture_button.configure(state="normal")
                status += f" · свежий растр #{record[0]}"
            else:
                status += " · свежей матрицы нет"
        self.live.set(status)
        self.timer = self.window.after(500, self.refresh)

    def capture(self):
        self.snapshot = None
        self.reference = None
        self.path = ()
        self.frontier = None
        self.plan_button.configure(state="disabled")
        self.pose_button.configure(state="disabled")
        self.meta.set("Снимок не выбран")
        reader = self.read_reader()
        try:
            self.snapshot = capture_snapshot(reader.grid_preview() if reader else None, time.monotonic())
        except ValueError as exc:
            self.result.set(str(exc))
        else:
            s = self.snapshot
            g = s.grid
            self.meta.set(f"Снимок #{s.sequence} · {g.width} × {g.height} · {g.resolution:.4f} м/px · global_map={s.frame.global_map}\n"
                          f"offset={g.offset} · pose={s.frame.pose_hint} · timestamp={s.frame.stamp}\n"
                          "Гипотеза: offset — нижний левый угол, строки идут сверху вниз. Не проверено. Промежуточные оттенки: неизвестно.")
            if s.projected_pose() is not None:
                self.pose_button.configure(state="normal")
            self.result.set("Выберите опорную точку на снимке (клик) или гипотезу позы.")
        self.render()

    def select_reference(self, point):
        self.reference = point
        self.path = ()
        self.frontier = None
        self.plan_button.configure(state="normal")
        self.result.set(f"Опорная точка: {point} (пиксели снимка). Не навигационная поза.")
        self.render()

    def use_pose(self):
        if self.snapshot:
            point = self.snapshot.projected_pose()
            if point is not None:
                self.select_reference(point)

    def click(self, event):
        if not self.snapshot or not self.bounds:
            return
        ox, oy, w, h = self.bounds
        if ox <= event.x < ox+w and oy <= event.y < oy+h:
            g = self.snapshot.grid
            self.select_reference((int((event.x-ox)*g.width/w), int((event.y-oy)*g.height/h)))

    def plan(self):
        if self.snapshot is None or self.reference is None:
            return
        p = self.snapshot.plan(self.reference)
        self.path, self.frontier = p.path, p.frontier
        self.result.set(f"{PLAN_STATUS.get(p.status,p.status)} · изучено {p.observed_percent:.1f}% · путь {max(0,len(p.path)-1)*self.snapshot.grid.resolution:.2f} м · радиус эрозии {p.radius_cells} кл.")
        self.render()

    def render(self):
        c = self.canvas
        c.delete("all")
        self.bounds = None
        if not self.snapshot:
            c.create_text(c.winfo_width()/2, c.winfo_height()/2, fill="#c6d2de", text="Нет зафиксированного растра")
            return
        g = self.snapshot.grid
        ppm, w, h = grayscale_ppm(g.pixels, g.width, g.height, max(1,min(1600,c.winfo_width())), max(1,min(1200,c.winfo_height())))
        self.image = tk.PhotoImage(master=self.window, data=ppm, format="PPM")
        ox, oy = (c.winfo_width()-w)/2, (c.winfo_height()-h)/2
        self.bounds = ox, oy, w, h
        c.create_image(ox, oy, anchor="nw", image=self.image)
        def center(p):
            return ox+(p[0]+.5)*w/g.width, oy+(p[1]+.5)*h/g.height
        if len(self.path)>1:
            c.create_line(*[v for p in self.path for v in center(p)], fill="#e69f36", width=2)
        if self.frontier is not None:
            x,y = center(self.frontier)
            c.create_oval(x-4,y-4,x+4,y+4,fill="#e69f36",outline="")
        point = self.snapshot.projected_pose()
        if point is not None:
            x,y = center(point)
            c.create_line(x-7,y,x+7,y,fill="#3ba8dd",width=2)
            c.create_line(x,y-7,x,y+7,fill="#3ba8dd",width=2)
        if self.reference is not None:
            x,y = center(self.reference)
            c.create_oval(x-5,y-5,x+5,y+5,outline="#16a980",width=2)

    def close(self):
        if self.timer is not None:
            self.window.after_cancel(self.timer)
        self.window.grab_release()
        self.window.destroy()
