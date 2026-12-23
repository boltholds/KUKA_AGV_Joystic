"""Live, receive-only map diagnostics; local planning uses a frozen native grid."""
import math
import time
import tkinter as tk
from tkinter import ttk, filedialog, messagebox

import numpy as np
from online_mapping import OnlineMap, frontier_mask, raster_metrics, save_diagnostic
from live_exploration_panel import PLAN_STATUS
from exploration import MAX_PLAN_CELLS


class OnlineMappingDialog:
    def __init__(self, parent, read_reader):
        self.previous_grab = parent.grab_current()
        self.window = tk.Toplevel(parent)
        self.window.title("KUKA | Онлайн-картография — наблюдение")
        self.window.geometry("1050x780")
        self.window.minsize(720,550)
        self.window.transient(parent)
        self.window.protocol("WM_DELETE_WINDOW", self.close)
        self.reader = read_reader
        self.model = OnlineMap()
        self.timer = None
        self.frozen = False
        self.snapshot = self.cloud = None
        self.accumulated = ()
        self.endpoint = None
        self.reference = self.plan = self.bounds = self.image = None
        self.view = tk.StringVar(value="Облако NNG")
        self.merge = tk.BooleanVar(value=True)
        self.auto_view = tk.BooleanVar(value=True)
        self.show_frontiers = tk.BooleanVar(value=False)
        self.status = tk.StringVar()
        self.metrics = tk.StringVar()
        self.result = tk.StringVar(value="Ожидание данных")
        ttk.Label(self.window,text="Онлайн-картография KUKA",font=("Segoe UI",16,"bold")).pack(anchor="w",padx=12,pady=(12,4))
        ttk.Label(self.window,textvariable=self.status,wraplength=950).pack(fill="x",padx=12)
        bar = ttk.Frame(self.window)
        bar.pack(fill="x",padx=12,pady=8)
        combo = ttk.Combobox(bar,state="readonly",textvariable=self.view,
                             values=("Облако NNG","Штатный растр"),width=19)
        combo.pack(side="left")
        combo.bind("<<ComboboxSelected>>",self.select_view)
        self.freeze_button = ttk.Button(bar,text="Зафиксировать",command=self.toggle)
        self.freeze_button.pack(side="left",padx=5)
        self.plan_button = ttk.Button(bar,text="Маршрут",command=self.make_plan,state="disabled")
        self.plan_button.pack(side="left",padx=5)
        self.save_button = ttk.Button(bar,text="Сохранить ZIP…",command=self.save,state="disabled")
        self.save_button.pack(side="left")
        ttk.Button(bar,text="Закрыть",command=self.close).pack(side="right")
        options=ttk.Frame(self.window);options.pack(fill="x",padx=12)
        ttk.Checkbutton(options,text="Автовыбор свежего слоя",variable=self.auto_view,
                        command=self.choose_layer).pack(side="left")
        ttk.Checkbutton(options,text="Фронтиры (необязательно)",variable=self.show_frontiers,
                        command=self.render).pack(side="left",padx=6)
        ttk.Checkbutton(options,text="Накопление при неизменной позе",variable=self.merge,
                        command=self.render).pack(side="left",padx=6)
        ttk.Label(self.window,textvariable=self.metrics,wraplength=950).pack(fill="x",padx=12)
        self.canvas = tk.Canvas(self.window,bg="#15212c",highlightthickness=0)
        self.canvas.pack(fill="both",expand=True,padx=12,pady=8)
        self.canvas.bind("<Configure>",lambda _: self.render())
        self.canvas.bind("<Button-1>",self.click)
        ttk.Label(self.window,textvariable=self.result,wraplength=950).pack(fill="x",padx=12)
        ttk.Label(self.window,text="Точки NNG — наблюдения, не матрица занятости. Голубой — гипотезы поз; янтарный — граница/маршрут. "
                  "План только на снимке штатного растра по ручной опорной точке. Команды роботу не отправляются.",
                  wraplength=950).pack(fill="x",padx=12,pady=(4,12))
        self.window.grab_set()
        self.refresh()

    def refresh(self):
        reader = self.reader()
        now = time.monotonic()
        if reader is None:
            self.model.update(None,None,None,now)
            status = "NNG не подключён"
        else:
            s = reader.status(now)
            active = s["state"] == "Receiving"
            self.model.update(reader if active else None,reader.preview() if active else None,
                              reader.grid_preview() if active else None,now)
            status = f"NNG: {s['state']} · кадров {s['frames']} · с растром {s['grid_frames']}"
        self.status.set(("СНИМОК | " if self.frozen else "LIVE | ")+status)
        if not self.frozen:
            previous = (self.cloud,self.snapshot)
            self.cloud,self.snapshot = self.model.cloud,self.model.snapshot
            self.accumulated = self.model.accumulated()
            self.endpoint = reader.address if reader else None
            self.freeze_button.configure(state="normal" if self.cloud or self.snapshot else "disabled")
            self.result.set("Выберите слой. Для планирования зафиксируйте штатный растр." if self.snapshot else self.model.grid_error)
            # Render latest data at bounded rate; no drawing on the receiver thread.
            if self.auto_view.get():
                self.view.set("Штатный растр" if self.snapshot else "Облако NNG")
            if previous != (self.cloud,self.snapshot):
                self.render()
        self.timer = self.window.after(500,self.refresh)

    def select_view(self,_):
        self.auto_view.set(False)
        self.render()

    def choose_layer(self):
        if self.auto_view.get():
            self.view.set("Штатный растр" if self.snapshot else "Облако NNG")
        self.render()

    def toggle(self):
        if not self.frozen:
            if not (self.cloud or self.snapshot):
                return
            # Recheck freshness at the moment of freezing, not only last UI poll.
            now = time.monotonic()
            reader = self.reader()
            if reader is None or reader is not self.model.source or reader.status(now)['state'] != 'Receiving':
                return
            if self.cloud and not 0 <= now-self.cloud.received <= 3:
                self.cloud = None
                self.accumulated = ()
            if self.snapshot and not 0 <= now-self.snapshot.received <= 3:
                self.snapshot = None
            if not (self.cloud or self.snapshot):
                self.render()
                return
            self.frozen = True
            self.freeze_button.configure(text="Продолжить LIVE")
            self.save_button.configure(state="normal")
            self.result.set("Снимок. На слое растра выберите опорную точку кликом." if self.snapshot else
                            "Снимок облака. Нет растра — маршрут недоступен.")
        else:
            self.frozen = False
            self.reference = self.plan = None
            self.freeze_button.configure(text="Зафиксировать")
            self.save_button.configure(state="disabled")
            self.plan_button.configure(state="disabled")
            self.result.set("Ожидание следующего LIVE-кадра")
            self.cloud = self.snapshot = None
            self.accumulated = ()
        self.render()

    def render(self):
        c = self.canvas
        c.delete("all")
        self.bounds = None
        raster = self.view.get() == "Штатный растр"
        can_plan=(self.snapshot is not None and
                  self.snapshot.grid.width*self.snapshot.grid.height<=MAX_PLAN_CELLS)
        self.plan_button.configure(state="normal" if raster and self.frozen and can_plan and self.reference is not None else "disabled")
        if raster:
            if self.snapshot is None:
                self.metrics.set("Штатная матрица не получена")
                c.create_text(c.winfo_width()/2,c.winfo_height()/2,fill="#c6d2de",text="Нет штатного растра. Переключитесь на облако NNG.")
                return
            g = self.snapshot.grid
            mask = frontier_mask(g) if self.show_frontiers.get() else None
            free, occ, unknown = raster_metrics(g)
            self.metrics.set(f"Растр #{self.snapshot.sequence} · {g.width} × {g.height} · {g.resolution:.3f} м/px · "
                             f"свободно {free:.2f} м² · занято {occ:.2f} м² · неизвестно {unknown:.2f}% · " +
                             (f"ячеек фронтира {int(mask.sum())}" if mask is not None else "фронтиры скрыты") +
                             (" · большой растр: только просмотр" if not can_plan else ""))
            raw = np.frombuffer(g.pixels,dtype=np.uint8).reshape(g.height,g.width)
            rgb = np.repeat(raw[:,:,None],3,axis=2)
            if mask is not None:rgb[mask] = (230,159,54)
            ratio = min(max(1,min(1400,c.winfo_width()))/g.width,max(1,min(1000,c.winfo_height()))/g.height)
            w,h = max(1,int(g.width*ratio)),max(1,int(g.height*ratio))
            scaled = rgb[np.arange(h)*g.height//h][:,np.arange(w)*g.width//w]
            ppm = f"P6\n{w} {h}\n255\n".encode()+scaled.tobytes()
            self.image = tk.PhotoImage(master=self.window,data=ppm,format="PPM")
            ox,oy = (c.winfo_width()-w)/2,(c.winfo_height()-h)/2
            c.create_image(ox,oy,anchor="nw",image=self.image)
            self.bounds = ox,oy,w,h
            def center(p):
                return ox+(p[0]+.5)*w/g.width,oy+(p[1]+.5)*h/g.height
            if self.plan and len(self.plan.path)>1:
                c.create_line(*[v for p in self.plan.path for v in center(p)],fill="#ffb534",width=3)
            if self.reference is not None:
                x,y = center(self.reference)
                c.create_oval(x-5,y-5,x+5,y+5,outline="#16a980",width=2)
            return
        cloud = self.cloud
        if cloud is None:
            self.metrics.set("Нет свежего облака NNG")
            c.create_text(c.winfo_width()/2,c.winfo_height()/2,fill="#c6d2de",text="Ожидание облака NNG")
            return
        points = self.accumulated if self.merge.get() and self.accumulated else cloud.points
        self.metrics.set(f"Облако #{cloud.sequence} · точек в кадре {len(cloud.points)} · на экране {len(points)} · "
                         f"гипотез поз {len(cloud.trace)} · координаты mapper-local, не зарегистрированы")
        trace = tuple(p[:2] for p in cloud.trace)
        bounds = tuple(points)+trace+((cloud.pose[:2],) if cloud.pose else ())
        if not bounds:
            return
        minx,miny = map(min,zip(*bounds))
        maxx,maxy = map(max,zip(*bounds))
        spanx,spany = max(1,maxx-minx),max(1,maxy-miny)
        scale = max(.001,min(max(1,c.winfo_width()-50)/spanx,max(1,c.winfo_height()-50)/spany))
        mx,my = (minx+maxx)/2,(miny+maxy)/2
        def screen(p):
            return c.winfo_width()/2+(p[0]-mx)*scale,c.winfo_height()/2-(p[1]-my)*scale
        for p in points[::max(1,math.ceil(len(points)/4000))]:
            x,y = screen(p)
            c.create_rectangle(x-1,y-1,x+1,y+1,fill="#65d6b1",outline="")
        # Discrete pose hints only, no interpolated trajectory across dropped frames.
        for p in trace:
            x,y = screen(p)
            c.create_oval(x-2,y-2,x+2,y+2,fill="#3ba8dd",outline="")
        if cloud.pose:
            x,y = screen(cloud.pose)
            c.create_oval(x-6,y-6,x+6,y+6,outline="#3ba8dd",width=2)
            yaw = cloud.pose[2]
            c.create_line(x,y,x+18*math.cos(yaw),y-18*math.sin(yaw),fill="#3ba8dd",width=2)
        c.create_line(20,c.winfo_height()-22,20+min(scale,max(1,c.winfo_width()-40)),c.winfo_height()-22,fill="#c6d2de")
        c.create_text(20,c.winfo_height()-35,anchor="w",fill="#c6d2de",text=f"{min(1,max(1,c.winfo_width()-40)/scale):.2f} м (гипотеза)")

    def click(self,event):
        if not self.frozen or self.snapshot is None or self.bounds is None or self.snapshot.grid.width*self.snapshot.grid.height>MAX_PLAN_CELLS:
            return
        ox,oy,w,h = self.bounds
        if ox <= event.x < ox+w and oy <= event.y < oy+h:
            g = self.snapshot.grid
            self.reference = int((event.x-ox)*g.width/w),int((event.y-oy)*g.height/h)
            self.plan = None
            self.result.set(f"Ручная опорная точка: {self.reference} (пиксели снимка)")
            self.render()

    def make_plan(self):
        if not self.frozen or not self.snapshot or self.reference is None:
            return
        try:
            self.plan = self.snapshot.plan(self.reference)
        except ValueError as exc:
            self.result.set(str(exc))
            return
        p = self.plan
        self.result.set(f"{PLAN_STATUS.get(p.status,p.status)} · путь {max(0,len(p.path)-1)*self.snapshot.grid.resolution:.2f} м")
        self.render()

    def save(self):
        if not self.frozen:
            return
        path = filedialog.asksaveasfilename(parent=self.window,defaultextension=".zip",filetypes=[("Диагностический ZIP","*.zip")])
        if path:
            try:
                save_diagnostic(path,self.snapshot,self.cloud,self.endpoint)
            except (ValueError,OSError) as exc:
                messagebox.showerror("Сохранение",str(exc),parent=self.window)
            else:
                self.result.set("Диагностический архив сохранён. Не навигационная карта.")

    def close(self):
        if self.timer is not None:
            self.window.after_cancel(self.timer)
        self.window.grab_release()
        self.window.destroy()
        if self.previous_grab is not None and self.previous_grab.winfo_exists():
            self.previous_grab.grab_set()
