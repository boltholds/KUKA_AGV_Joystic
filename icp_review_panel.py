"""Offline-only comparison of odometry and experimental ICP."""
from pathlib import Path
import queue
import threading
import tkinter as tk
from tkinter import ttk, filedialog
from mappinglog_review import read_mappinglog, analyze, render, cell
from icp_review import correct, read_scanlog

class ICPReviewDialog:
    def __init__(self,parent):
        self.window=tk.Toplevel(parent)
        self.window.title("KUKA | ICP — офлайн-сравнение")
        self.window.geometry("1120x650")
        self.results=queue.Queue(maxsize=1)
        self.status=tk.StringVar(value="Откройте mappinglog или JSONL ключевых кадров.")
        bar=ttk.Frame(self.window,padding=10); bar.pack(fill="x")
        self.open_button=ttk.Button(bar,text="Открыть запись…",command=self.open); self.open_button.pack(side="left")
        ttk.Label(bar,textvariable=self.status,wraplength=870).pack(side="left",padx=10)
        body=ttk.Frame(self.window,padding=8); body.pack(fill="both",expand=True)
        self.panes=[]
        for title in ("По одометрии","После ICP + повторяемость"):
            pane=ttk.LabelFrame(body,text=title,padding=5); pane.pack(side="left",fill="both",expand=True)
            label=ttk.Label(pane); label.pack(); self.panes.append(label)
        ttk.Label(self.window,padding=10,wraplength=1080,text="Одинаковый масштаб. Бирюзовый — повторяемые отражения; оранжевый — противоречивые; серый — неопределённые. ICP экспериментальный: без loop closure, маски людей и подтверждения локализации. Фон не означает свободный проезд.").pack(fill="x")
        self.images=[]

    def open(self):
        path=filedialog.askopenfilename(parent=self.window,filetypes=[("Лазерные записи","*.mappinglog *.jsonl"),("Все файлы","*")])
        if not path: return
        self.open_button.configure(state="disabled")
        self.status.set("Офлайн-анализ…")
        self.images=[]
        for p in self.panes:p.configure(image="")
        def worker():
            try:
                scans=read_mappinglog(path) if Path(path).suffix.lower()==".mappinglog" else read_scanlog(path)
                result=correct(scans)
                raw=analyze(scans); aligned=analyze(result.scans)
                all_cells=list(raw.hits)+list(aligned.hits)+[cell(o,raw.resolution) for o in raw.origins+aligned.origins]
                bounds=(min(x for x,y in all_cells),max(x for x,y in all_cells),min(y for x,y in all_cells),max(y for x,y in all_cells))
                self.results.put((Path(path).name,result,render(raw,True,bounds=bounds),render(aligned,True,bounds=bounds)))
            except Exception as exc:
                self.results.put(str(exc))
        threading.Thread(target=worker,daemon=True).start()
        self.window.after(100,self.poll)

    def poll(self):
        try: data=self.results.get_nowait()
        except queue.Empty:
            self.window.after(100,self.poll); return
        self.open_button.configure(state="normal")
        if isinstance(data,str):
            self.status.set("Ошибка: "+data); return
        name,result,raw,aligned=data
        self.images=[tk.PhotoImage(master=self.window,data=p,format="PPM") for p in (raw,aligned)]
        for label,image in zip(self.panes,self.images): label.configure(image=image)
        rms="—" if result.median_rms is None else f"{1000*result.median_rms:.1f} мм"
        self.status.set(f"{name} · {len(result.scans)} сканов · исправлено {result.accepted}, совпало без поправки {result.stable}, отклонено {result.rejected}, опорных {result.anchors} · медиана RMS {rms}")
