"""Offline inspection UI for native KUKA map bundles."""
import tkinter as tk
from tkinter import ttk, filedialog, messagebox
import math
import tarfile
import zipfile
from map_bundle import load_bundle, load_nng_capture, pixel_xy, pixel_cell, match_points, nng_translation_hypothesis
from mapping_preview import grayscale_ppm
from exploration import plan_frontier


class MapManagerDialog:
    def __init__(self,parent):
        self.window=tk.Toplevel(parent)
        self.window.title("KUKA | Менеджер карт — офлайн")
        self.window.geometry("1120x790")
        self.window.minsize(800,600)
        self.window.transient(parent)
        self.window.grab_set()
        self.bundle=None; self.nng=None; self.reference=None; self.route=()
        self.photo=None; self.geometry=None
        self.summary=tk.StringVar(value="Откройте архив карты или YAML рядом с PGM")
        self.result=tk.StringVar(value="Карта не загружена")
        self.scan_index=tk.StringVar()
        self.vertex_index=tk.StringVar()
        self.show_rays=tk.BooleanVar(value=True)
        ttk.Label(self.window,text="Менеджер карт KUKA",font=("Segoe UI",16,"bold")).pack(anchor="w",padx=12,pady=(10,3))
        bar=ttk.Frame(self.window);bar.pack(fill="x",padx=12,pady=5)
        for label,fn in (("Открыть карту…",self.open_map),("Открыть NNG ZIP…",self.open_nng),
                         ("Сопоставить точки",self.compare),("План от опорной точки",self.plan)):
            ttk.Button(bar,text=label,command=fn).pack(side="left",padx=(0,5))
        ttk.Button(bar,text="Закрыть",command=self.window.destroy).pack(side="right")
        ttk.Label(self.window,textvariable=self.summary,wraplength=1050).pack(fill="x",padx=12)
        body=ttk.Frame(self.window);body.pack(fill="both",expand=True,padx=12,pady=6)
        self.canvas=tk.Canvas(body,bg="#15212c",highlightthickness=0)
        self.canvas.pack(side="left",fill="both",expand=True)
        self.canvas.bind("<Configure>",lambda _:self.render())
        self.canvas.bind("<Button-1>",self.click)
        side=ttk.Frame(body,width=285); side.pack(side="right",fill="y",padx=(10,0))
        ttk.Label(side,text="Граф и сканы",font=("Segoe UI",11,"bold")).pack(anchor="w")
        ttk.Label(side,text="Вершина (гипотеза NNG):").pack(anchor="w",pady=(8,0))
        self.vertex_box=ttk.Combobox(side,textvariable=self.vertex_index,state="readonly",width=27)
        self.vertex_box.pack(fill="x");self.vertex_box.bind("<<ComboboxSelected>>",self.choose_vertex)
        ttk.Label(side,text="Исходный скан:").pack(anchor="w",pady=(8,0))
        self.scan_box=ttk.Combobox(side,textvariable=self.scan_index,state="readonly",width=27)
        self.scan_box.pack(fill="x");self.scan_box.bind("<<ComboboxSelected>>",lambda _:self.changed())
        ttk.Checkbutton(side,text="Показать лучи",variable=self.show_rays,command=self.render).pack(anchor="w",pady=6)
        self.details=tk.Text(side,width=34,height=21,wrap="word",state="disabled")
        self.details.pack(fill="both",expand=True)
        ttk.Label(self.window,textvariable=self.result,wraplength=1050).pack(fill="x",padx=12,pady=4)
        ttk.Label(self.window,text="Бирюзовый: вершины · синий: сохранённый скан · пурпурный: NNG (гипотеза) · янтарный: маршрут. Клик — ручная опорная точка. Никаких команд роботу.",wraplength=1050).pack(fill="x",padx=12,pady=(0,10))

    def open_map(self):
        path=filedialog.askopenfilename(parent=self.window,filetypes=[("KUKA map","*.tar.gz *.zip *.yaml"),("All files","*.*")])
        if not path:return
        try:b=load_bundle(path)
        except (ValueError,OSError,tarfile.TarError,zipfile.BadZipFile,TypeError) as exc:
            messagebox.showerror("Карта",str(exc),parent=self.window);return
        self.bundle=b;self.nng=None;self.route=();self.reference=None
        self.vertex_box["values"]=[str(v.id) for v in b.vertices]
        self.scan_box["values"]=[f"{i+1}: Laser {s.sensor_id}" for i,s in enumerate(b.scans)]
        self.vertex_index.set("");self.scan_index.set("")
        if b.vertices:self.vertex_box.current(0);self.reference=pixel_cell(b.raster,b.vertices[0].pose[:2])
        if b.scans:self.scan_box.current(0)
        r=b.raster;hist=b.histogram()
        self.summary.set(f"{r.name} · {r.width} × {r.height} · {r.resolution:g} м/px · свободно {hist[255]*r.resolution**2:.2f} м² · неизвестно {(hist[128]+hist['other'])/len(r.pixels)*100:.2f}%")
        detail=(f"Вершины: {len(b.vertices)}\nРёбра: {len(b.edges)}\nСканы: {len(b.scans)}\n"
                f"0: {hist[0]} · 128: {hist[128]}\n255: {hist[255]} · другие: {hist['other']}\n\n"
                +"\n".join(b.files)+"\n\n"+"\n".join(b.notes))
        self.details.configure(state="normal");self.details.delete("1.0","end");self.details.insert("1.0",detail);self.details.configure(state="disabled")
        self.changed()

    def open_nng(self):
        if not self.bundle:
            self.result.set("Сначала откройте карту");return
        path=filedialog.askopenfilename(parent=self.window,filetypes=[("NNG ZIP","*.zip")])
        if not path:return
        try:self.nng=load_nng_capture(path)
        except (ValueError,OSError,zipfile.BadZipFile) as exc:
            messagebox.showerror("NNG",str(exc),parent=self.window);return
        self.changed()

    def vertex(self):
        i=self.vertex_box.current()
        return self.bundle.vertices[i] if self.bundle and 0<=i<len(self.bundle.vertices) else None

    def scan(self):
        i=self.scan_box.current()
        return self.bundle.scans[i] if self.bundle and 0<=i<len(self.bundle.scans) else None

    def choose_vertex(self,event=None):
        v=self.vertex()
        self.reference=pixel_cell(self.bundle.raster,v.pose[:2]) if v else None
        self.changed()

    def changed(self):
        self.route=()
        v=self.vertex()
        self.result.set("Опорная точка не является реальной позой" if not v else
                        f"Вершина {v.id}: x={v.pose[0]:.3f}, y={v.pose[1]:.3f}, θ={math.degrees(v.pose[2]):.2f}° · только сохранённая поза")
        self.render()

    def compare(self):
        if not self.bundle:return
        r=self.bundle.raster
        result=[]
        try:
            s=self.scan()
            if s:
                m=match_points(r,s.endpoints())
                result.append(f"Исходный скан: {m.matched}/{m.total} в 15 см (не независимая проверка)")
            v=self.vertex()
            if self.nng and v:
                name,f=self.nng;m=match_points(r,nng_translation_hypothesis(f,v))
                result.append(f"NNG {name}: {m.matched}/{m.total} в 15 см (только сдвиг, гипотеза)")
        except ValueError as exc:result.append(str(exc))
        self.result.set(" · ".join(result) or "Нет сканов для сравнения")

    def plan(self):
        if not self.bundle or self.reference is None:
            self.result.set("Выберите опорную точку");return
        try:p=plan_frontier(self.bundle.raster,self.reference)
        except ValueError as exc:self.route=();self.result.set(str(exc))
        else:
            self.route=p.path
            self.result.set(f"{p.status} · путь {max(0,len(p.path)-1)*self.bundle.raster.resolution:.2f} м · неизвестные/серые ячейки заблокированы")
        self.render()

    def click(self,event):
        if not self.geometry:return
        x,y,w,h=self.geometry
        if x<=event.x<x+w and y<=event.y<y+h:
            r=self.bundle.raster
            self.reference=(int((event.x-x)*r.width/w),int((event.y-y)*r.height/h))
            self.route=()
            self.result.set(f"Ручная опорная точка {self.reference} · ячейка {r.pixels[self.reference[1]*r.width+self.reference[0]]}")
            self.render()

    def render(self):
        c=self.canvas;c.delete("all");self.geometry=None
        if not self.bundle:
            c.create_text(c.winfo_width()/2,c.winfo_height()/2,fill="#c6d2de",text="Откройте комплект карты")
            return
        r=self.bundle.raster
        ppm,w,h=grayscale_ppm(r.pixels,r.width,r.height,max(1,min(1600,c.winfo_width())),max(1,min(1200,c.winfo_height())))
        self.photo=tk.PhotoImage(master=self.window,data=ppm,format="PPM")
        x,y=(c.winfo_width()-w)/2,(c.winfo_height()-h)/2
        self.geometry=x,y,w,h
        c.create_image(x,y,anchor="nw",image=self.photo)
        def project(p):
            p=pixel_xy(r,p)
            p[:,0]=x+p[:,0]*w/r.width;p[:,1]=y+p[:,1]*h/r.height
            return p
        def inside(p):return x<=p[0]<x+w and y<=p[1]<y+h
        vpoints={v.id:tuple(p) for v,p in zip(self.bundle.vertices,project([v.pose[:2] for v in self.bundle.vertices]))}
        for a,b in self.bundle.edges:
            if inside(vpoints[a]) and inside(vpoints[b]):c.create_line(*vpoints[a],*vpoints[b],fill="#1b9b84")
        s=self.scan()
        if s:
            origin=project([s.laser_pose[:2]])[0]
            points=project(s.endpoints())
            if self.show_rays.get() and inside(origin):
                for p in points[::max(1,len(points)//250)]:
                    if inside(p):c.create_line(*origin,*p,fill="#6592ba",stipple="gray25")
            for px,py in points[::max(1,len(points)//3000)]:
                if inside((px,py)):c.create_oval(px-1,py-1,px+1,py+1,fill="#397fc4",outline="")
        v=self.vertex()
        if self.nng and v:
            points=project(nng_translation_hypothesis(self.nng[1],v))
            for px,py in points[::max(1,len(points)//3000)]:
                if inside((px,py)):c.create_oval(px-1,py-1,px+1,py+1,fill="#b54bcf",outline="")
        for px,py in vpoints.values():
            if inside((px,py)):c.create_oval(px-3,py-3,px+3,py+3,fill="#22bc9a",outline="")
        def center(p):return x+(p[0]+.5)*w/r.width,y+(p[1]+.5)*h/r.height
        if len(self.route)>1:c.create_line(*[v for p in self.route for v in center(p)],fill="#efab35",width=2)
        if self.reference:
            px,py=center(self.reference);c.create_oval(px-5,py-5,px+5,py+5,outline="#16a980",width=2)
