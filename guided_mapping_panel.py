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
        ttk.Label(self.window,text="Управляемая картография",font=("Segoe UI",16,"bold")).pack(anchor="w",padx=12,pady=(12,3))
        ttk.Label(self.window,textvariable=self.live,wraplength=1050).pack(fill="x",padx=12)
        top=ttk.Frame(self.window); top.pack(fill="x",padx=12,pady=6)
        ttk.Button(top,text="Открыть карту…",command=self.open_map).pack(side="left")
        self.capture_button=ttk.Button(top,text="Зафиксировать NNG-растр",command=self.capture,state="disabled")
        self.capture_button.pack(side="left",padx=5)
        self.save_button=ttk.Button(top,text="Сохранить черновик…",command=self.save,state="disabled")
        self.save_button.pack(side="left")
        ttk.Button(top,text="Закрыть",command=self.close).pack(side="right")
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
        if (self.start is not None or self.goals or self.allowed or self.forbidden or self.pending):
            if not messagebox.askyesno("Новый снимок","Привязка между снимками не подтверждена. Очистить текущую разметку?",parent=self.window):
                return
        self.raster,self.source=raster,source
        self.clear()
        self.info.set(f"{source['label']} · {raster.width} × {raster.height} · {raster.resolution:.3f} м/px · НЕ ЗАРЕГИСТРИРОВАНО")

    def open_map(self):
        path=filedialog.askopenfilename(parent=self.window,filetypes=[("KUKA карты","*.yaml *.zip *.tar.gz"),("Все файлы","*.*")])
        if not path:
            return
        try:
            r=load_bundle(path).raster
            self.replace_map(r,{"kind":"saved","label":r.name,"origin_raw":r.origin})
        except (ValueError,OSError,TypeError,tarfile.TarError,zipfile.BadZipFile) as exc:
            messagebox.showerror("Карта",str(exc),parent=self.window)

    def capture(self):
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
        self.start=self.plan=None
        self.goals.clear();self.allowed.clear();self.forbidden.clear();self.pending.clear();self.pending_kind=None
        self.mode.set("Старт")
        self.result.set("Выберите старт, затем цели и зоны." if self.raster else "Нет снимка")
        self.render()

    def changed(self,message):
        self.plan=None
        self.result.set(message)
        self.render()

    def click(self,event):
        if not self.raster or not self.bounds:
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
        if not self.pending or not self.raster:
            return
        try:
            pts=validate_polygon(self.pending,self.raster.width,self.raster.height)
        except ValueError as exc:
            self.result.set(str(exc));return
        zones=self.allowed if self.pending_kind=="Разрешённая зона" else self.forbidden
        zones.append(pts);self.pending.clear();self.pending_kind=None
        self.changed("Зона добавлена. Проверка маршрута требуется заново.")

    def cancel_polygon(self):
        self.pending.clear();self.pending_kind=None
        self.changed("Рисование отменено.")

    def undo(self):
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
        if self.raster is None or self.start is None or not self.goals or self.pending:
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
        if self.raster is None or self.pending:
            return
        path=filedialog.asksaveasfilename(parent=self.window,defaultextension=".json",filetypes=[("Guided draft JSON","*.json")])
        if not path:return
        try:
            doc=draft_document(self.raster,self.source,self.start,self.goals,self.allowed,self.forbidden)
            Path(path).write_text(json.dumps(doc,ensure_ascii=False,indent=2),encoding="utf-8")
        except (ValueError,OSError) as exc:
            messagebox.showerror("Черновик",str(exc),parent=self.window)
        else:self.result.set("Черновик сохранён. Не является заданием роботу.")

    def render(self):
        c=self.canvas;c.delete("all");self.bounds=None
        self.plan_button.configure(state="normal" if self.raster and self.start is not None and self.goals and not self.pending else "disabled")
        self.save_button.configure(state="normal" if self.raster and not self.pending else "disabled")
        self.listbox.delete(0,tk.END)
        if self.start is not None:self.listbox.insert(tk.END,f"Старт: {self.start}")
        for i,p in enumerate(self.goals):
            tag=""
            if self.plan:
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
        if self.start is not None:
            x,y=center(self.start);c.create_oval(x-6,y-6,x+6,y+6,outline="#16a980",width=3)
            c.create_text(x,y-13,text="S",fill="#16a980",font=("Segoe UI",10,"bold"))
        for i,p in enumerate(self.goals):
            x,y=center(p)
            color="#ffb534" if self.plan is None or i<self.plan.reached else "#e86f62"
            c.create_oval(x-9,y-9,x+9,y+9,fill=color,outline="#263442")
            c.create_text(x,y,text=str(i+1),fill="#15212c",font=("Segoe UI",9,"bold"))

    def close(self):
        if self.timer is not None:self.window.after_cancel(self.timer)
        self.window.grab_release()
        self.window.destroy()
