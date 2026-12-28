"""Offline-only SE(2) survey cycle UI; reads telemetry solely for information."""
import math
import time
import tkinter as tk
from tkinter import ttk
from auto_mapping import diagnostic_lines
from survey_cycle import SurveyCycle
from map_view import AGV_LENGTH_M, AGV_WIDTH_M


class AutoMappingDialog:
    def __init__(self,parent,read_records):
        self.window=tk.Toplevel(parent)
        self.window.title("KUKA | Цикл картографии SE(2) — симуляция")
        self.window.geometry("1000x790")
        self.window.minsize(720,550)
        self.window.transient(parent)
        self.window.protocol("WM_DELETE_WINDOW",self.close)
        self.read_records=read_records
        self.sim=SurveyCycle()
        self.running=False; self.timer=None; self.diagnostic_timer=None
        ttk.Label(self.window,text="Цикл картографии SE(2)",font=("Segoe UI",16,"bold")).pack(anchor="w",padx=14,pady=(12,3))
        ttk.Label(self.window,text="Синтетическое помещение · идеальная поза и лучевой датчик · без управления роботом").pack(anchor="w",padx=14)
        bar=ttk.Frame(self.window); bar.pack(fill="x",padx=14,pady=(8,4))
        self.search=ttk.Button(bar,text="Найти цель",command=self.propose); self.search.pack(side="left")
        self.choice=ttk.Combobox(bar,state="disabled",width=35); self.choice.pack(side="left",padx=4)
        self.choice.bind("<<ComboboxSelected>>",lambda _:self.select())
        self.confirm=ttk.Button(bar,text="Подтвердить цель",command=self.approve); self.confirm.pack(side="left")
        ttk.Button(bar,text="Сброс",command=self.reset).pack(side="right")
        row=ttk.Frame(self.window); row.pack(fill="x",padx=14,pady=(0,8))
        self.resume=ttk.Button(row,text="Продолжить",command=self.start); self.resume.pack(side="left")
        self.pause_button=ttk.Button(row,text="Пауза",command=self.pause); self.pause_button.pack(side="left",padx=4)
        self.step_button=ttk.Button(row,text="Один шаг",command=self.single); self.step_button.pack(side="left")
        ttk.Button(row,text="Закрыть",command=self.close).pack(side="right")
        self.stats=tk.StringVar()
        ttk.Label(self.window,textvariable=self.stats,wraplength=950,justify="left").pack(fill="x",padx=14)
        self.canvas=tk.Canvas(self.window,background="#101820",highlightthickness=0)
        self.canvas.pack(fill="both",expand=True,padx=14,pady=8)
        self.canvas.bind("<Configure>",lambda _:self.render())
        ttk.Label(self.window,text="Белое — наблюдалось свободным · серое — неизвестно · чёрное — препятствие\nЗелёный — пройденный путь · жёлтый — предложенный маршрут · бирюзовый — фронтиры последнего плана").pack(anchor="w",padx=14)
        self.diag=tk.StringVar()
        ttk.Label(self.window,textvariable=self.diag,wraplength=950,justify="left").pack(fill="x",padx=14,pady=8)
        self.window.grab_set()
        self.render()
        self.refresh_diagnostics()

    def propose(self):
        if self.sim.phase!="ready": return
        self.sim.propose()
        values=[]
        if self.sim.phase=="confirm":
            values=[f"Цель {i+1} · {c.length_m:.2f} м · повороты {c.turns}" for i,c in enumerate(self.sim.report.candidates)]
        self.choice.configure(values=values)
        if values: self.choice.current(0)
        else: self.choice.set("")
        self.render()

    def select(self):
        if self.sim.select(self.choice.current()): self.render()

    def approve(self):
        if self.sim.approve(): self.start()

    def start(self):
        if self.running or self.sim.phase!="moving":return
        self.running=True
        self.tick()

    def pause(self):
        self.running=False
        if self.timer is not None:
            self.window.after_cancel(self.timer); self.timer=None
        self.render()

    def tick(self):
        self.timer=None
        if not self.running:return
        self.sim.step()
        if self.sim.phase=="moving":
            self.render()
            self.timer=self.window.after(65,self.tick)
        else:
            self.running=False
            if self.sim.phase=="ready": self.propose()
            else: self.render()

    def single(self):
        self.pause()
        if self.sim.step() and self.sim.phase=="ready": self.propose()
        else: self.render()

    def reset(self):
        self.pause(); self.sim=SurveyCycle()
        self.choice.configure(values=()); self.choice.set("")
        self.render()

    def refresh_diagnostics(self):
        self.diag.set(diagnostic_lines(self.read_records(),time.monotonic()))
        self.diagnostic_timer=self.window.after(1000,self.refresh_diagnostics)

    def render(self):
        s=self.sim; w,h=s.truth.width,s.truth.height
        z=max(.1,min(self.canvas.winfo_width()/w,self.canvas.winfo_height()/h))
        ox=(self.canvas.winfo_width()-z*w)/2; oy=(self.canvas.winfo_height()-z*h)/2
        palette={0:"#101820",128:"#808080",255:"#e7eef6"}
        c=self.canvas; c.delete("all")
        data=s.observed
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
        if s.report and s.phase in ("confirm","moving"):
            for group in s.report.clusters:
                for x,y in group:
                    c.create_rectangle(ox+x*z,oy+y*z,ox+(x+1)*z,oy+(y+1)*z,fill="#22c9aa",outline="")
        line(s.trace,"#199e78"); line((s.pose,)+s.path,"#dc941d")
        def body(pose,color,fill=""):
            x,y=center(pose); yaw=pose[2]; co,si=math.cos(yaw),math.sin(yaw)
            a,b=AGV_LENGTH_M/2,AGV_WIDTH_M/2; scale=z/s.truth.resolution
            def point(u,v):return x+scale*(co*u-si*v),y-scale*(si*u+co*v)
            pts=[point(u,v) for u,v in ((a,b),(a,-b),(-a,-b),(-a,b))]
            c.create_polygon(*[v for p in pts for v in p],fill=fill,outline=color,width=2)
            c.create_line(x,y,*point(a,0),fill=color,width=2)
        if s.candidate and s.path:
            body(s.candidate.poses[-1],"#dc941d")
        body(s.pose,"#65d6b1","#284254")
        self.stats.set(f"{s.status} · Наблюдалось {s.observed_percent:.1f}% растра · Путь {s.distance_m:.1f} м · Развороты {s.turns}\n"
                       f"Маршрутов завершено {s.completed} · Планирований {s.replans} · Сканов {s.scans} · Новых ячеек за маршрут {s.route_gain} · Всего {s.total_gain}"+
                       (f" · Состояний последнего плана {s.report.expanded}" if s.report else ""))
        self.search.configure(state="normal" if s.phase=="ready" else "disabled")
        self.choice.configure(state="readonly" if s.phase=="confirm" else "disabled")
        self.confirm.configure(state="normal" if s.phase=="confirm" else "disabled")
        self.resume.configure(state="normal" if s.phase=="moving" and not self.running else "disabled")
        self.pause_button.configure(state="normal" if self.running else "disabled")
        self.step_button.configure(state="normal" if s.phase=="moving" and not self.running else "disabled")

    def close(self):
        self.pause()
        if self.diagnostic_timer is not None:self.window.after_cancel(self.diagnostic_timer)
        self.window.grab_release()
        self.window.destroy()
