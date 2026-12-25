"""Standalone offline viewer; no robot clients, export or navigation hooks."""
from collections import Counter
from pathlib import Path
import queue
import threading
import tkinter as tk
from tkinter import ttk, filedialog
from mappinglog_review import read_mappinglog, analyze, render

class MappinglogReviewDialog:
    def __init__(self,parent):
        self.window=tk.Toplevel(parent)
        self.window.title("KUKA | Mappinglog — сравнение наблюдений")
        self.window.transient(parent)
        self.window.grab_set()
        self.window.protocol("WM_DELETE_WINDOW",self.window.destroy)
        self.results=queue.Queue()
        self.status=tk.StringVar(value="Выберите локальный .mappinglog; сеть не используется.")
        bar=ttk.Frame(self.window,padding=10); bar.pack(fill="x")
        self.open_button=ttk.Button(bar,text="Открыть mappinglog…",command=self.open); self.open_button.pack(side="left")
        ttk.Label(bar,textvariable=self.status,wraplength=690).pack(side="left",padx=12)
        body=ttk.Frame(self.window,padding=8); body.pack(fill="both",expand=True)
        self.panes=[]
        for title in ("Все отражения","Повторяемость и противоречия"):
            pane=ttk.LabelFrame(body,text=title,padding=5); pane.pack(side="left",fill="both",expand=True)
            label=ttk.Label(pane); label.pack(); self.panes.append(label)
        ttk.Label(self.window,padding=8,text="Бирюзовый — повторяемые; оранжевый — противоречивые; серый — неопределённые; синий — позиции лидаров.\n"
          "Чёрный фон не означает свободный проезд. Офлайн-диагностика по одометрии; движущиеся люди не идентифицированы.").pack(fill="x")
        self.images=[]
    def open(self):
        path=filedialog.askopenfilename(parent=self.window,filetypes=[("KUKA mappinglog","*.mappinglog")])
        if not path: return
        self.open_button.configure(state="disabled")
        self.status.set("Анализ записи…")
        self.images=[]
        for p in self.panes: p.configure(image="")
        def worker():
            try:
                review=analyze(read_mappinglog(path))
                self.results.put((Path(path).name,review,render(review,False),render(review,True)))
            except Exception as exc:
                self.results.put(str(exc))
        threading.Thread(target=worker,daemon=True).start()
        self.window.after(100,self.poll)
    def poll(self):
        try: result=self.results.get_nowait()
        except queue.Empty:
            self.window.after(100,self.poll); return
        self.open_button.configure(state="normal")
        if isinstance(result,str):
            self.status.set("Ошибка: "+result); return
        name,review,raw,filtered=result
        self.images=[tk.PhotoImage(master=self.window,data=p,format="PPM") for p in (raw,filtered)]
        for label,image in zip(self.panes,self.images): label.configure(image=image)
        counts=Counter(review.categories.values())
        self.status.set(f"{name} · {review.scans} кадров · {review.returns} отражений · сетка {review.resolution*100:g} см\n"
                        f"Ячейки: повторяемые {counts['repeated']}, спорные {counts['conflict']}, неопределённые {counts['uncertain']}")
