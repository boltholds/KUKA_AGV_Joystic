"""Guided SLAM editor: operator goals, zones and offline A* preview."""
import json
from pathlib import Path
import tarfile
import time
import zipfile
import tkinter as tk
from tkinter import ttk, filedialog, messagebox

from guided_mapping import (MAX_GOALS, MAX_ZONES, MAX_VERTICES, validate_raster,
                            validate_polygon, plan_guided, draft_document)
from live_exploration import capture_snapshot
from guided_execution import GuidedSimulation
from map_bundle import load_bundle
from mapping_preview import grayscale_ppm

STATUS = {
    "complete":"Все цели достижимы на снимке",
    "start_blocked":"Габарит старта пересекает неизвестную, занятую или запрещённую область",
    "goal_blocked":"Габарит следующей цели пересекает неизвестную, занятую или запрещённую область",
    "unreachable":"Следующая цель недостижима в исследованной разрешённой области",
    "budget":"Достигнут лимит расчёта; оставшиеся цели не проверены",
}


class GuidedMappingDialog:
    def __init__(self,parent,read_reader):
        self.window=tk.Toplevel(parent)
        self.window.title("KUKA | Guided SLAM — план оператора")
        self.window.geometry("1120x780")
        self.window.minsize(760,590)
        self.window.transient(parent)
        self.window.protocol("WM_DELETE_WINDOW",self.close)
        self.reader=read_reader
        self.raster=self.source=self.image=self.bounds=None
        self.start=self.plan=None
        self.goals=[]; self.allowed=[]; self.forbidden=[]
        self.pending=[]; self.pending_kind=None
        self.mode=tk.StringVar(value="Старт")
        self.info=tk.StringVar(value="Откройте сохранённую карту или зафиксируйте штатный NNG-растр.")
        self.result=tk.StringVar(value="Нет снимка")
        self.live=tk.StringVar()
        self.timer=None
        self.sim=None;self.sim_timer=None;self.sim_running=False;self.sim_task=None
        ttk.Label(self.window,text="Управляемая картография",font=("Segoe UI",16,"bold")).pack(anchor="w",padx=12,pady=(12,3))
        ttk.Label(self.window,textvariable=self.live,wraplength=1050).pack(fill="x",padx=12)
        top=ttk.Frame(self.window); top.pack(fill="x",padx=12,pady=6)
        ttk.Button(top,text="Открыть карту…",command=self.open_map).pack(side="left")
        self.capture_button=ttk.Button(top,text="Зафиксировать NNG-растр",command=self.capture,state="disabled")
        self.capture_button.pack(side="left",padx=5)
        self.save_button=ttk.Button(top,text="Сохранить черновик…",command=self.save,state="disabled")
        self.save_button.pack(side="left")
        ttk.Button(top,text="Симуляция",command=self.open_simulation).pack(side="left",padx=5)
        ttk.Button(top,text="LIVE KUKA…",command=self.open_live).pack(side="left")
        ttk.Button(top,text="Закрыть",command=self.close).pack(side="right")
        simbar=ttk.Frame(self.window);simbar.pack(fill="x",padx=12,pady=(0,5))
        self.run_button=ttk.Button(simbar,text="Исполнить (симуляция)",command=self.run_sim,state="disabled")
        self.run_button.pack(side="left")
        self.pause_button=ttk.Button(simbar,text="Пауза",command=self.pause_sim,state="disabled")
        self.pause_button.pack(side="left",padx=5)
        self.step_button=ttk.Button(simbar,text="Шаг",command=self.single_sim,state="disabled")
        self.step_button.pack(side="left")
        self.sim_info=tk.StringVar(value="Реальное исполнение не подключено")
        ttk.Label(simbar,textvariable=self.sim_info,wraplength=550).pack(side="left",padx=10)
        ttk.Label(self.window,textvariable=self.info,wraplength=1050).pack(fill="x",padx=12)
        middle=ttk.Frame(self.window);middle.pack(fill="both",expand=True,padx=12,pady=8)
        self.canvas=tk.Canvas(middle,bg="#15212c",highlightthickness=0)
        self.canvas.pack(side="left",fill="both",expand=True)
        self.canvas.bind("<Configure>",lambda _:self.render())
        self.canvas.bind("<Button-1>",self.click)
        side=ttk.Frame(middle,width=245);side.pack(side="right",fill="y",padx=(10,0))
        ttk.Label(side,text="Редактор",font=("Segoe UI",12,"bold")).pack(anchor="w")
        for label in ("Старт","Цели","Разрешённая зона","Запретная зона"):
            ttk.Radiobutton(side,text=label,variable=self.mode,value=label).pack(anchor="w",pady=2)
        ttk.Button(side,text="Завершить полигон",command=self.finish_polygon).pack(fill="x",pady=(6,2))
        ttk.Button(side,text="Отменить рисование",command=self.cancel_polygon).pack(fill="x",pady=2)
        ttk.Button(side,text="Удалить последнее (режим)",command=self.undo).pack(fill="x",pady=2)
        ttk.Button(side,text="Очистить разметку",command=self.clear).pack(fill="x",pady=2)
        self.plan_button=ttk.Button(side,text="Построить A* маршрут",command=self.calculate,state="disabled")
        self.plan_button.pack(fill="x",pady=8)
        ttk.Label(side,text="Точки маршрута").pack(anchor="w",pady=(6,2))
        self.listbox=tk.Listbox(side,width=27,height=10,exportselection=False)
        self.listbox.pack(fill="both",expand=True)
        self.zone_info=tk.StringVar()
        ttk.Label(side,textvariable=self.zone_info,wraplength=235).pack(fill="x",pady=5)
        ttk.Label(self.window,textvariable=self.result,wraplength=1050).pack(fill="x",padx=12)
        ttk.Label(self.window,text="Бирюзовый — старт/разрешённая зона · красный — запретная зона · янтарный — цели и путь. "
                  "Клик задаёт пиксель; для зоны задайте ≥3 вершины и завершите полигон. "
                  "Только снимок, не подтверждённая поза. Команды движения отсутствуют.",
                  wraplength=1050).pack(fill="x",padx=12,pady=(4,12))
        self.window.grab_set()
        self.refresh()

    def refresh(self):
        reader=self.reader()
        msg="NNG не подключён"
        ready=False
        if reader:
            now=time.monotonic();s=reader.status(now)
            msg=f"NNG: {s['state']} · кадров {s['frames']} · растров {s['grid_frames']}"
            if s["state"]=="Receiving":
                try:
                    capture_snapshot(reader.grid_preview(),now)
                    ready=True
                except ValueError:
                    pass
        self.live.set(msg+(" · свежий растр доступен" if ready else " · свежей матрицы нет"))
        self.capture_button.configure(state="normal" if ready else "disabled")
        self.timer=self.window.after(750,self.refresh)

    def replace_map(self,raster,source):
        validate_raster(raster)
        self.pause_sim()
        if (self.start is not None or self.goals or self.allowed or self.forbidden or self.pending):
            if not messagebox.askyesno("Новый снимок","Привязка между снимками не подтверждена. Очистить текущую разметку?",parent=self.window):
                return
        self.sim=None;self.sim_task=None
        self.raster,self.source=raster,source
        self.clear()
        self.info.set(f"{source['label']} · {raster.width} × {raster.height} · {raster.resolution:.3f} м/px · НЕ ЗАРЕГИСТРИРОВАНО")

    def open_map(self):
        self.pause_sim()
        path=filedialog.askopenfilename(parent=self.window,filetypes=[("KUKA карты","*.yaml *.zip *.tar.gz"),("Все файлы","*.*")])
        if not path:
            return
        try:
            r=load_bundle(path).raster
            self.replace_map(r,{"kind":"saved","label":r.name,"origin_raw":r.origin})
        except (ValueError,OSError,TypeError,tarfile.TarError,zipfile.BadZipFile) as exc:
            messagebox.showerror("Карта",str(exc),parent=self.window)

    def capture(self):
        self.pause_sim()
        reader=self.reader()
        now=time.monotonic()
        try:
            if reader is None or reader.status(now)["state"]!="Receiving":
                raise ValueError("Нет свежего NNG-потока")
            s=capture_snapshot(reader.grid_preview(),now)
            self.replace_map(s.grid,{"kind":"native_snapshot","label":f"NNG #{s.sequence}",
                "sequence":s.sequence,"stamp":s.frame.stamp,"offset_raw":s.grid.offset,
                "global_map":s.frame.global_map,"endpoint":reader.address})
        except ValueError as exc:
            self.result.set(str(exc))

    def clear(self):
        self.pause_sim()
        self.sim_task=None
        if self.sim:
            self.sim.status="ready"
        self.start=self.sim.position if self.sim else None
        self.plan=None
        self.goals.clear();self.allowed.clear();self.forbidden.clear();self.pending.clear();self.pending_kind=None
        self.mode.set("Старт")
        self.result.set("Выберите старт, затем цели и зоны." if self.raster else "Нет снимка")
        self.render()

    def changed(self,message):
        self.plan=None
        if self.sim:
            self.sim_task=None
            self.sim.status="ready"
            self.start=self.sim.position
        self.result.set(message)
        self.render()

    def click(self,event):
        if self.sim_running or not self.raster or not self.bounds:
            return
        ox,oy,w,h=self.bounds
        if not (ox<=event.x<ox+w and oy<=event.y<oy+h):
            return
        p=(int((event.x-ox)*self.raster.width/w),int((event.y-oy)*self.raster.height/h))
        mode=self.mode.get()
        if self.pending and mode!=self.pending_kind:
            self.result.set("Сначала завершите или отмените текущий полигон.")
            return
        if mode=="Старт":
            if self.sim:
                self.result.set("В симуляции старт соответствует текущей позе.");return
            self.start=p
        elif mode=="Цели":
            if len(self.goals)>=MAX_GOALS:
                self.result.set("Максимум 20 целей.");return
            self.goals.append(p)
        else:
            zones=self.allowed if mode=="Разрешённая зона" else self.forbidden
            if len(zones)>=MAX_ZONES or len(self.pending)>=MAX_VERTICES:
                self.result.set("Лимит: 8 зон каждого типа, 24 вершины.");return
            if p in self.pending:
                self.result.set("Вершина уже существует. Используйте «Завершить полигон».");return
            self.pending_kind=mode;self.pending.append(p)
        self.changed(f"{mode}: {p} · черновик, пиксели")

    def finish_polygon(self):
        if self.sim_running or not self.pending or not self.raster:
            return
        try:
            pts=validate_polygon(self.pending,self.raster.width,self.raster.height)
        except ValueError as exc:
            self.result.set(str(exc));return
        zones=self.allowed if self.pending_kind=="Разрешённая зона" else self.forbidden
        zones.append(pts);self.pending.clear();self.pending_kind=None
        self.changed("Зона добавлена. Проверка маршрута требуется заново.")

    def cancel_polygon(self):
        if self.sim_running:return
        self.pending.clear();self.pending_kind=None
        self.changed("Рисование отменено.")

    def undo(self):
        if self.sim_running:return
        if self.pending:
            self.pending.pop()
            if not self.pending:self.pending_kind=None
        else:
            mode=self.mode.get()
            if mode=="Старт":self.start=None
            else:
                items={"Цели":self.goals,"Разрешённая зона":self.allowed,"Запретная зона":self.forbidden}[mode]
                if items:items.pop()
        self.changed("Разметка изменена.")

    def calculate(self):
        if self.sim_running or self.raster is None or self.start is None or not self.goals or self.pending:
            return
        self.plan=None
        try:
            self.plan=plan_guided(self.raster,self.start,self.goals,self.allowed,self.forbidden)
        except ValueError as exc:
            self.result.set(str(exc))
        else:
            p=self.plan
            self.result.set(f"{STATUS[p.status]} · целей {p.reached}/{len(self.goals)} · "
                            f"префикс {p.length_m:.2f} м · допустимых центров {p.candidate_cells} · радиус эрозии {p.radius_cells} кл. · только геометрия")
        self.render()

    def save(self):
        if self.sim_running or self.raster is None or self.pending:
            return
        path=filedialog.asksaveasfilename(parent=self.window,defaultextension=".json",filetypes=[("Guided draft JSON","*.json")])
        if not path:return
        try:
            doc=draft_document(self.raster,self.source,self.start,self.goals,self.allowed,self.forbidden)
            Path(path).write_text(json.dumps(doc,ensure_ascii=False,indent=2),encoding="utf-8")
        except (ValueError,OSError) as exc:
            messagebox.showerror("Черновик",str(exc),parent=self.window)
        else:self.result.set("Черновик сохранён. Не является заданием роботу.")

    def open_simulation(self):
        self.pause_sim()
        if self.start is not None or self.goals or self.allowed or self.forbidden or self.pending:
            if not messagebox.askyesno("Симуляция","Открыть синтетическое помещение и очистить текущую разметку?",parent=self.window):
                return
        self.sim=GuidedSimulation()
        self.sim_task=None
        self.raster=self.sim.raster()
        self.source={"kind":"simulation","label":"Синтетическое помещение"}
        self.clear()
        self.mode.set("Цели")
        self.info.set("СИМУЛЯЦИЯ · выбирайте цели в том числе в серой области · поза и лучи синтетические")
        self.result.set("Расставьте цели. При движении карта обновляется после каждого шага.")
        self.render()

    def open_live(self):
        self.pause_sim()
        from online_mapping_panel import OnlineMappingDialog
        OnlineMappingDialog(self.window,self.reader)

    def prepare_sim(self):
        if not self.sim or not self.goals or self.pending:
            return False
        task=(tuple(self.goals),tuple(self.allowed),tuple(self.forbidden))
        if self.sim_task!=task:
            try:
                self.sim.set_task(*task)
            except ValueError as exc:
                self.result.set(str(exc));return False
            self.sim_task=task
        return self.sim.status=="running"

    def run_sim(self):
        if self.sim_running or not self.prepare_sim():
            return
        self.sim_running=True
        self.sim_tick()

    def pause_sim(self):
        self.sim_running=False
        if self.sim_timer is not None:
            self.window.after_cancel(self.sim_timer);self.sim_timer=None
        if hasattr(self,"canvas"):
            self.render()
        elif hasattr(self,"run_button"):
            self.sim_buttons()

    def single_sim(self):
        self.pause_sim()
        if self.prepare_sim():
            self.advance_sim()

    def sim_tick(self):
        self.sim_timer=None
        if not self.sim_running:
            return
        self.advance_sim()
        if self.sim.status=="running":
            self.sim_timer=self.window.after(120,self.sim_tick)
        else:
            self.pause_sim()

    def advance_sim(self):
        self.sim.step()
        self.raster=self.sim.raster()
        self.start=self.sim.position
        self.plan=None
        statuses={"running":"Движение и сканирование (симуляция)","complete":"Все цели выполнены в симуляции",
                  "pending":"Цель ожидает: нет известной позиции ближе к цели",
                  "start_blocked":"Габарит старта заблокирован","goal_blocked":"Цель занята или запрещена",
                  "limit":"Лимит шагов","invalid":"Нарушение инварианта симуляции"}
        self.result.set(statuses.get(self.sim.status,self.sim.status))
        self.render()

    def sim_buttons(self):
        enabled=bool(self.sim and self.goals and not self.pending and not self.sim_running and
                     (self.sim_task is None or self.sim.status=="running"))
        self.run_button.configure(state="normal" if enabled else "disabled")
        self.step_button.configure(state="normal" if enabled else "disabled")
        self.pause_button.configure(state="normal" if self.sim_running else "disabled")
        if self.sim:
            self.sim_info.set(f"СИМ · целей {self.sim.reached if self.sim_task else 0}/{len(self.goals)} · "
                              f"изучено {self.sim.observed_percent:.1f}% · путь {self.sim.distance_m:.1f} м")
        else:
            self.sim_info.set("Реальное исполнение не подключено")

    def render(self):
        self.sim_buttons()
        c=self.canvas;c.delete("all");self.bounds=None
        self.plan_button.configure(state="normal" if not self.sim_running and self.raster and self.start is not None and self.goals and not self.pending else "disabled")
        self.save_button.configure(state="normal" if not self.sim_running and self.raster and not self.pending else "disabled")
        self.listbox.delete(0,tk.END)
        if self.start is not None:self.listbox.insert(tk.END,f"Старт: {self.start}")
        for i,p in enumerate(self.goals):
            tag=""
            if self.sim and self.sim_task:
                tag=" ✓" if i<self.sim.reached else " · ожид."
            elif self.plan:
                tag=" ✓" if i<self.plan.reached else " · ожид."
            self.listbox.insert(tk.END,f"{i+1}: {p}{tag}")
        self.zone_info.set(f"Разрешённых: {len(self.allowed)} · запретных: {len(self.forbidden)}\nВершин в работе: {len(self.pending)}")
        if self.raster is None:
            c.create_text(c.winfo_width()/2,c.winfo_height()/2,fill="#c6d2de",text="Нет зафиксированного растра")
            return
        r=self.raster
        ppm,w,h=grayscale_ppm(r.pixels,r.width,r.height,max(1,min(1400,c.winfo_width())),max(1,min(1000,c.winfo_height())))
        self.image=tk.PhotoImage(master=self.window,data=ppm,format="PPM")
        ox,oy=(c.winfo_width()-w)/2,(c.winfo_height()-h)/2
        self.bounds=ox,oy,w,h
        c.create_image(ox,oy,anchor="nw",image=self.image)
        def center(p):return ox+(p[0]+.5)*w/r.width,oy+(p[1]+.5)*h/r.height
        def coords(seq):return [v for p in seq for v in center(p)]
        for zones,color in ((self.allowed,"#26bd96"),(self.forbidden,"#ef5350")):
            for poly in zones:
                c.create_polygon(*coords(poly),fill=color,stipple="gray25",outline=color,width=2)
        if len(self.pending)>1:
            c.create_line(*coords(self.pending),fill="#26bd96" if self.pending_kind=="Разрешённая зона" else "#ef5350",width=2,dash=(4,3))
        for p in self.pending:
            x,y=center(p);c.create_oval(x-3,y-3,x+3,y+3,fill="#fff",outline="")
        if self.plan and len(self.plan.path)>1:
            path=self.plan.path
            corners=[path[0]]
            for a,b,d in zip(path,path[1:],path[2:]):
                if (b[0]-a[0],b[1]-a[1])!=(d[0]-b[0],d[1]-b[1]):
                    corners.append(b)
            corners.append(path[-1])
            c.create_line(*coords(corners),fill="#ffb534",width=3)
        if self.sim and len(self.sim.trace)>1:
            c.create_line(*coords(self.sim.trace),fill="#189e78",width=2)
        if self.start is not None:
            x,y=center(self.start);c.create_oval(x-6,y-6,x+6,y+6,outline="#16a980",width=3)
            c.create_text(x,y-13,text="S",fill="#16a980",font=("Segoe UI",10,"bold"))
        for i,p in enumerate(self.goals):
            x,y=center(p)
            color="#ffb534" if self.plan is None or i<self.plan.reached else "#e86f62"
            c.create_oval(x-9,y-9,x+9,y+9,fill=color,outline="#263442")
            c.create_text(x,y,text=str(i+1),fill="#15212c",font=("Segoe UI",9,"bold"))

    def close(self):
        self.pause_sim()
        if self.timer is not None:self.window.after_cancel(self.timer)
        self.window.grab_release()
        self.window.destroy()
