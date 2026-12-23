"""Offline-only UI; reads telemetry snapshots for information."""
import time
import tkinter as tk
from tkinter import ttk
from auto_mapping import Simulation, diagnostic_lines
from map_view import AGV_LENGTH_M, AGV_WIDTH_M

class AutoMappingDialog:
    def __init__(self,parent,read_records):
        self.window=tk.Toplevel(parent)
        self.window.title("KUKA | Автоматическая картография — симуляция")
        self.window.geometry("900x760")
        self.window.minsize(630,550)
        self.window.transient(parent)
        self.window.protocol("WM_DELETE_WINDOW",self.close)
        self.read_records=read_records
        self.sim=Simulation()
        self.running=False
        self.timer=None
        self.diagnostic_timer=None
        ttk.Label(self.window,text="Автоматическая картография",font=("Segoe UI",16,"bold")).pack(anchor="w",padx=14,pady=(12,3))
        ttk.Label(self.window,text="Синтетическое помещение · реальный робот не управляется").pack(anchor="w",padx=14)
        bar=ttk.Frame(self.window); bar.pack(fill="x",padx=14,pady=8)
        ttk.Button(bar,text="Старт / продолжить",command=self.start).pack(side="left")
        ttk.Button(bar,text="Пауза",command=self.pause).pack(side="left",padx=4)
        ttk.Button(bar,text="Шаг",command=self.single).pack(side="left")
        ttk.Button(bar,text="Сброс",command=self.reset).pack(side="left",padx=4)
        ttk.Button(bar,text="Закрыть",command=self.close).pack(side="right")
        self.stats=tk.StringVar()
        ttk.Label(self.window,textvariable=self.stats).pack(anchor="w",padx=14)
        self.canvas=tk.Canvas(self.window,background="#101820",highlightthickness=0)
        self.canvas.pack(fill="both",expand=True,padx=14,pady=8)
        self.canvas.bind("<Configure>",lambda _:self.render())
        ttk.Label(self.window,text="Белое — свободно · серое — неизвестно · чёрное — препятствие · зелёное — пройденный путь").pack(anchor="w",padx=14)
        self.diag=tk.StringVar()
        ttk.Label(self.window,textvariable=self.diag,wraplength=860,justify="left").pack(fill="x",padx=14,pady=8)
        self.window.grab_set()
        self.render()
        self.refresh_diagnostics()
    def start(self):
        if self.running or self.sim.finished:return
        self.running=True
        self.tick()
    def pause(self):
        self.running=False
        if self.timer is not None:
            self.window.after_cancel(self.timer); self.timer=None
    def tick(self):
        self.timer=None
        if not self.running:return
        self.sim.step()
        self.render()
        if self.sim.finished:self.running=False
        else:self.timer=self.window.after(45,self.tick)
    def single(self):
        self.pause(); self.sim.step(); self.render()
    def reset(self):
        self.pause(); self.sim=Simulation(); self.render()
    def refresh_diagnostics(self):
        self.diag.set(diagnostic_lines(self.read_records(),time.monotonic()))
        self.diagnostic_timer=self.window.after(1000,self.refresh_diagnostics)
    def render(self):
        s=self.sim; w,h=s.truth.width,s.truth.height
        z=max(1,int(min(self.canvas.winfo_width()/w,self.canvas.winfo_height()/h)))
        ox=(self.canvas.winfo_width()-z*w)/2; oy=(self.canvas.winfo_height()-z*h)/2
        palette={0:"#101820",128:"#808080",255:"#e7eef6"}
        c=self.canvas; c.delete("all")
        data=s.observed
        # Run-length draw each raster row, avoiding thousands of individual pixels.
        for y in range(h):
            x=0
            while x<w:
                end=x+1; v=data[y*w+x]
                while end<w and data[y*w+end]==v:end+=1
                c.create_rectangle(ox+x*z,oy+y*z,ox+end*z,oy+(y+1)*z,fill=palette[v],outline="")
                x=end
        def center(p):return ox+(p[0]+.5)*z,oy+(p[1]+.5)*z
        def line(points,color):
            if len(points)>1:c.create_line(*[v for p in points for v in center(p)],fill=color,width=2)
        line(s.trace,"#199e78"); line((s.position,)+s.path,"#dc941d")
        if s.frontier is not None:
            x,y=center(s.frontier); c.create_oval(x-4,y-4,x+4,y+4,fill="#dc941d",outline="")
        x,y=center(s.position)
        heading_horizontal=len(s.trace)<2 or s.trace[-2][0]!=s.position[0]
        a,b=((AGV_LENGTH_M,AGV_WIDTH_M) if heading_horizontal else (AGV_WIDTH_M,AGV_LENGTH_M))
        a*=z/(2*s.truth.resolution); b*=z/(2*s.truth.resolution)
        c.create_rectangle(x-a,y-b,x+a,y+b,fill="#284254",outline="#65d6b1",width=2)
        c.create_oval(x-2,y-2,x+2,y+2,fill="white",outline="")
        self.stats.set(f"{s.status}   ·   Изучено {s.observed_percent:.1f}% растра   ·   Путь {s.distance_m:.1f} м   ·   Перепланирований {s.replans}")
    def close(self):
        self.pause()
        if self.diagnostic_timer is not None:self.window.after_cancel(self.diagnostic_timer)
        self.window.grab_release()
        self.window.destroy()
