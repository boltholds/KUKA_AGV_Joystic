"""Frozen-map exploration preview; simulation is only a moving pixel marker."""
import queue
import threading
import tkinter as tk
from tkinter import ttk
from PIL import Image, ImageDraw, ImageTk
from survey_frontier import frozen_raster, plan


class SurveyFrontierDialog:
    def __init__(self,parent,snapshot):
        self.model,self.origin,self.recorded_start=frozen_raster(snapshot)
        self.start=self.recorded_start; self.virtual=False
        self.report=None; self.busy=False; self.step=None
        self.events=queue.Queue(); self.window=tk.Toplevel(parent)
        self.window.title('SLAM — границы исследования и симуляция')
        self.window.geometry('1000x720'); self.window.minsize(620,450)
        self.window.transient(parent); self.window.protocol('WM_DELETE_WINDOW',self.close)
        self.window.bind('<Escape>',lambda e:self.close())
        bar=ttk.Frame(self.window,padding=8); bar.pack(fill='x')
        self.reset_button=ttk.Button(bar,text='Поза записи SLAM',command=self.reset); self.reset_button.pack(side='left')
        self.choice=ttk.Combobox(bar,state='readonly',width=32); self.choice.pack(side='left',padx=6)
        self.choice.bind('<<ComboboxSelected>>',lambda e:self.select())
        self.sim=ttk.Button(bar,text='Симуляция маршрута',command=self.animate,state='disabled'); self.sim.pack(side='left')
        self.status=tk.StringVar(value='')
        ttk.Label(self.window,textvariable=self.status,wraplength=900,padding=8).pack(fill='x')
        self.canvas=tk.Canvas(self.window,bg='#111e29',highlightthickness=0); self.canvas.pack(fill='both',expand=True)
        self.canvas.bind('<Configure>',lambda e:self.draw()); self.canvas.bind('<Button-1>',self.click)
        ttk.Label(self.window,text='Бирюзовый — фронтиры; синий — черновой путь; жёлтый — выбранная цель. Клик по карте — условный старт.\nСнимок неизменен: симуляция не получает новых сканов и не отправляет команд роботу.',padding=8).pack(fill='x')
        self.base=Image.frombytes('L',(self.model.width,self.model.height),self.model.pixels).convert('RGB')
        self.window.grab_set(); self.poll_id=self.window.after(60,self.poll)
        self.animation_id=None; self.geometry=None
        self.compute()

    def compute(self):
        if self.busy: return
        self.stop_animation(); self.busy=True; self.report=None
        self.choice.configure(values=()); self.choice.set(''); self.sim.configure(state='disabled'); self.reset_button.configure(state='disabled')
        self.status.set('Поиск фронтиров и маршрутов…'); self.draw()
        model,start=self.model,self.start
        def run():
            try: self.events.put((plan(model,start),None))
            except Exception as exc: self.events.put((None,str(exc)))
        threading.Thread(target=run,daemon=True).start()

    def poll(self):
        try: report,error=self.events.get_nowait()
        except queue.Empty: pass
        else:
            self.busy=False; self.reset_button.configure(state='normal'); self.report=report
            if error: self.status.set('Ошибка: '+error)
            elif report:
                self.choice.configure(values=[f'Цель {i+1} · {c.length_m:.2f} м · граница {c.frontier_m:.2f} м' for i,c in enumerate(report.candidates)])
                if report.candidates: self.choice.current(0)
                self.select()
            self.draw()
        self.poll_id=self.window.after(60,self.poll)

    def selected(self):
        i=self.choice.current()
        return self.report.candidates[i] if self.report and 0<=i<len(self.report.candidates) else None

    def select(self):
        self.stop_animation()
        report=self.report; candidate=self.selected()
        if report:
            self.status.set(('Условный старт' if self.virtual else 'Записанная поза SLAM')+f' · {report.status} · фронтиров {len(report.clusters)} · целей {len(report.candidates)} · геометрический радиус {report.radius_cells*self.model.resolution:.2f} м'+(f' · путь {candidate.length_m:.2f} м' if candidate else ''))
        self.sim.configure(state='normal' if candidate and len(candidate.path)>1 else 'disabled')
        self.draw()

    def reset(self):
        if not self.busy:
            self.virtual=False; self.start=self.recorded_start; self.compute()

    def click(self,event):
        if self.busy or self.geometry is None: return
        left,top,w,h=self.geometry
        if left<=event.x<left+w and top<=event.y<top+h:
            self.start=(int((event.x-left)*self.model.width/w),int((event.y-top)*self.model.height/h))
            self.virtual=True; self.compute()

    def draw(self):
        w,h=self.canvas.winfo_width(),self.canvas.winfo_height()
        if w<10 or h<10: return
        im=self.base.copy(); d=ImageDraw.Draw(im)
        if self.report:
            for group in self.report.clusters: d.point(group,fill='#22c9aa')
        factor=min((w-10)/im.width,(h-10)/im.height)
        rw,rh=max(1,int(im.width*factor)),max(1,int(im.height*factor)); l,t=(w-rw)//2,(h-rh)//2
        im=im.resize((rw,rh),Image.Resampling.NEAREST); d=ImageDraw.Draw(im)
        def xy(p): return ((p[0]+.5)*rw/self.model.width,(p[1]+.5)*rh/self.model.height)
        def dot(p,color,r=4):
            x,y=xy(p); d.ellipse((x-r,y-r,x+r,y+r),fill=color)
        candidate=self.selected()
        if self.report:
            for c in self.report.candidates: dot(c.goal,'#a4a9cf',3)
        if candidate:
            if len(candidate.path)>1: d.line([xy(p) for p in candidate.path],fill='#3686ee',width=3)
            dot(candidate.goal,'#ffd055',5)
            if self.step is not None: dot(candidate.path[self.step],'#fa774f',5)
        if self.start is not None: dot(self.start,'#35d9bd',5)
        self.photo=ImageTk.PhotoImage(im,master=self.window); self.geometry=l,t,rw,rh
        self.canvas.delete('all'); self.canvas.create_image(l,t,anchor='nw',image=self.photo)

    def animate(self):
        c=self.selected()
        if not c or self.busy: return
        self.stop_animation(); self.step=0; self.advance()

    def advance(self):
        self.animation_id=None
        c=self.selected()
        if not c or self.step is None: return
        self.draw()
        if self.step<len(c.path)-1:
            self.step=min(len(c.path)-1,self.step+max(1,len(c.path)//160))
            self.animation_id=self.window.after(60,self.advance)

    def stop_animation(self):
        if self.animation_id is not None:
            self.window.after_cancel(self.animation_id); self.animation_id=None
        self.step=None

    def close(self):
        self.stop_animation(); self.window.after_cancel(self.poll_id)
        self.window.grab_release(); self.window.destroy()
