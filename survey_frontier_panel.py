"""Frozen-map SE(2) exploration preview; no robot commands."""
import math
import queue
import threading
import time
import numpy as np
import tkinter as tk
from tkinter import ttk
from PIL import Image, ImageDraw, ImageTk
from survey_frontier import frozen_raster
from survey_se2 import plan_se2, ANGLE
from map_view import AGV_LENGTH_M, AGV_WIDTH_M
from survey_geometry import geometry as body_geometry
from survey_zones import rectangle, masks, MAX_ZONES


class SurveyFrontierDialog:
    def __init__(self,parent,snapshot,source=None):
        self.source=source; self.live=source is not None
        self.refresh_at=time.monotonic()+2.
        self.zones=[]; self.drag=None
        self.load_snapshot(snapshot)
        self.report=None; self.busy=False; self.step=None
        self.events=queue.Queue(); self.window=tk.Toplevel(parent)
        self.window.title('SLAM — SE(2): границы и симуляция')
        self.window.geometry('1000x720'); self.window.minsize(620,450)
        self.window.transient(parent); self.window.protocol('WM_DELETE_WINDOW',self.close)
        self.window.bind('<Escape>',lambda e:self.close())
        bar=ttk.Frame(self.window,padding=8); bar.pack(fill='x')
        self.reset_button=ttk.Button(bar,text='Поза записи SLAM',command=self.reset); self.reset_button.pack(side='left')
        self.choice=ttk.Combobox(bar,state='readonly',width=32); self.choice.pack(side='left',padx=6)
        self.choice.bind('<<ComboboxSelected>>',lambda e:self.select())
        self.heading_choice=ttk.Combobox(bar,state='disabled',width=7,values=[str(i*45)+'°' for i in range(8)])
        self.heading_choice.pack(side='left',padx=4); self.heading_choice.current(0)
        self.heading_choice.bind('<<ComboboxSelected>>',lambda e:self.change_heading())
        self.sim=ttk.Button(bar,text='Симуляция маршрута',command=self.animate,state='disabled'); self.sim.pack(side='left')
        zonebar=ttk.Frame(self.window,padding=(8,0,8,2)); zonebar.pack(fill='x')
        self.mode=tk.StringVar(value='start')
        self.zone_controls=[]
        for label,value in (('Старт','start'),('Приоритет','priority'),('Запрет исследования','forbidden')):
            b=ttk.Radiobutton(zonebar,text=label,value=value,variable=self.mode,command=self.cancel_drag)
            b.pack(side='left',padx=(0,8)); self.zone_controls.append(b)
        self.undo_zone=ttk.Button(zonebar,text='Отменить зону',command=self.remove_zone); self.undo_zone.pack(side='left',padx=4)
        self.clear_zones=ttk.Button(zonebar,text='Очистить зоны',command=self.remove_all_zones); self.clear_zones.pack(side='left')
        self.status=tk.StringVar(value='')
        ttk.Label(self.window,textvariable=self.status,wraplength=900,padding=8).pack(fill='x')
        self.canvas=tk.Canvas(self.window,bg='#111e29',highlightthickness=0); self.canvas.pack(fill='both',expand=True)
        self.canvas.bind('<Configure>',lambda e:self.draw()); self.canvas.bind('<Button-1>',self.click)
        self.canvas.bind('<B1-Motion>',self.drag_move); self.canvas.bind('<ButtonRelease-1>',self.drag_end)
        ttk.Label(self.window,text='Бирюзовый — фронтиры; синий — путь; жёлтый — цель; оранжевый — корпус; фиолетовый — неизвестные клетки под корпусом.\nНа остановленном снимке: клик — старт, перетаскивание — зона. Синяя заливка — приоритет, красная — запрет.\nЗоны ограничивают только черновой план; сканы не стираются, пути не отправляются роботу.',padding=8).pack(fill='x')
        self.poll_id=self.window.after(60,self.poll)
        self.animation_id=None; self.geometry=None
        self.compute()

    def load_snapshot(self,snapshot):
        model,origin,start=frozen_raster(snapshot)
        trail=snapshot.get('slam_trail',())
        body=body_geometry(np.frombuffer(model.pixels,dtype=np.uint8).reshape(model.height,model.width),origin,model.resolution,trail[-1] if trail else None)
        self.model,self.origin,self.recorded_start=model,origin,start
        self.zones=[]; self.drag=None
        self.body=body; self.start=start; self.virtual=False; self.invalid=False
        self.recorded_yaw=trail[-1][2] if trail else 0.; self.yaw=self.recorded_yaw
        self.revision=(snapshot.get('slam_accepted',0),bool(snapshot.get('loop_closure')))
        self.base=Image.frombytes('L',(model.width,model.height),model.pixels).convert('RGB')

    def refresh_live(self):
        if not self.live or self.busy or time.monotonic()<self.refresh_at: return
        self.refresh_at=time.monotonic()+2.
        snapshot,active=self.source()
        if snapshot is None:
            self.live=False; self.source=None; self.select(); return
        rev=(snapshot.get('slam_accepted',0),bool(snapshot.get('loop_closure')))
        if rev!=self.revision:
            try: self.load_snapshot(snapshot)
            except ValueError as exc:
                self.report=None; self.invalid=True
                self.choice.configure(values=()); self.choice.set(''); self.sim.configure(state='disabled'); self.reset_button.configure(state='disabled'); self.heading_choice.configure(state='disabled')
                self.status.set(f'Последний снимок {self.revision[0]} устарел: '+str(exc)); self.update_zone_controls(); self.draw()
                if not active: self.live=False; self.source=None
                return
            if not active: self.live=False; self.source=None
            self.compute()
        elif not active:
            self.live=False; self.source=None; self.select()

    def compute(self):
        if self.busy: return
        self.stop_animation(); self.busy=True; self.report=None
        self.choice.configure(values=()); self.choice.set(''); self.sim.configure(state='disabled'); self.reset_button.configure(state='disabled'); self.heading_choice.configure(state='disabled')
        self.update_zone_controls()
        self.status.set(f'Снимок {self.revision[0]} · поиск SE(2) …'); self.draw()
        model,start,yaw,zones=self.model,self.start,self.yaw,tuple(self.zones)
        def run():
            try:
                priority,forbidden=masks(model,zones)
                self.events.put((plan_se2(model,start,yaw,priority=priority,forbidden=forbidden,rank_gain=True),None))
            except Exception as exc: self.events.put((None,str(exc)))
        threading.Thread(target=run,daemon=True).start()

    def poll(self):
        try: report,error=self.events.get_nowait()
        except queue.Empty: pass
        else:
            self.busy=False; self.reset_button.configure(state='disabled' if self.live else 'normal'); self.report=report
            if error: self.status.set('Ошибка: '+error); self.update_zone_controls()
            elif report:
                self.choice.configure(values=[('★ ' if c.priority else '')+f'Цель {i+1} · {c.length_m:.2f} м · {c.gain_cells} кл.' for i,c in enumerate(report.candidates)])
                if report.candidates: self.choice.current(0)
                self.select()
            self.draw()
        self.refresh_live()
        self.poll_id=self.window.after(60,self.poll)

    def selected(self):
        i=self.choice.current()
        return self.report.candidates[i] if self.report and 0<=i<len(self.report.candidates) else None

    def select(self):
        self.stop_animation()
        report=self.report; candidate=self.selected()
        if report:
            mode='Живой предпросмотр' if self.live else ('Условный старт' if self.virtual else 'Записанная поза SLAM')
            priority_count=sum(z.kind=='priority' for z in self.zones)
            forbidden_count=sum(z.kind=='forbidden' for z in self.zones)
            self.status.set(mode+f' · снимок {self.revision[0]} · {report.status} · фронтиров {len(report.clusters)} · тонких клеток исключено {report.thin_rejected} · целей {len(report.candidates)} · SE(2) · состояний {report.expanded} · угол старта {math.degrees(self.yaw)%360:.1f}°'+(f' · путь {candidate.length_m:.2f} м · поворотов {candidate.turns} · граница {candidate.frontier_m:.2f} м · соседних неизвестных {candidate.gain_cells}' if candidate else '')+(f' · под записанным корпусом неизвестно {len(self.body.unknown)}, занято {self.body.occupied}' if self.body else '')+f' · зоны: приоритет {priority_count}, запрет {forbidden_count}'+(' · приоритетных целей пока нет' if priority_count and not any(c.priority for c in report.candidates) else ''))
        self.reset_button.configure(state='disabled' if self.live or self.busy or self.invalid else 'normal')
        self.heading_choice.configure(state='readonly' if self.virtual and not self.live and not self.busy and not self.invalid else 'disabled')
        self.sim.configure(state='normal' if not self.live and not self.invalid and candidate and len(candidate.path)>1 else 'disabled')
        self.update_zone_controls(); self.draw()

    def reset(self):
        if not self.busy and not self.live and not self.invalid:
            self.virtual=False; self.start=self.recorded_start; self.yaw=self.recorded_yaw; self.compute()

    def editable(self):
        return not self.live and not self.busy and not self.invalid

    def update_zone_controls(self):
        ok=self.editable()
        for b in self.zone_controls: b.configure(state='normal' if ok else 'disabled')
        for b in (self.undo_zone,self.clear_zones):
            b.configure(state='normal' if ok and self.zones else 'disabled')

    def cancel_drag(self):
        self.drag=None; self.canvas.delete('zone-draft')

    def remove_zone(self):
        if self.editable() and self.zones:
            self.zones.pop(); self.cancel_drag(); self.compute()

    def remove_all_zones(self):
        if self.editable() and self.zones:
            self.zones.clear(); self.cancel_drag(); self.compute()

    def pixel_at(self,event,clamp=False):
        if self.geometry is None: return None
        left,top,w,h=self.geometry
        if not clamp and not (left<=event.x<left+w and top<=event.y<top+h): return None
        return (max(0,min(self.model.width-1,math.floor((event.x-left)*self.model.width/w))),
                max(0,min(self.model.height-1,math.floor((event.y-top)*self.model.height/h))))

    def click(self,event):
        if not self.editable(): return
        p=self.pixel_at(event)
        if p is None: return
        kind=self.mode.get()
        if kind!='start':
            if len(self.zones)>=MAX_ZONES:
                self.status.set('Лимит: 16 зон на снимок. Удалите зону.'); return
            self.stop_animation(); self.drag=(kind,p,p); self.draw()
            return
        self.start=p
        if not self.virtual:
            self.heading_choice.current(round(self.recorded_yaw/ANGLE)%8)
        self.virtual=True; self.yaw=self.heading_choice.current()*ANGLE; self.compute()

    def drag_move(self,event):
        if not self.drag or not self.editable(): return
        p=self.pixel_at(event,clamp=True)
        if p is None: return
        self.drag=(self.drag[0],self.drag[1],p)
        self.draw_draft()

    def drag_end(self,event):
        if not self.drag: return
        kind,a,_=self.drag; self.cancel_drag()
        if not self.editable(): return
        b=self.pixel_at(event,clamp=True)
        if b is None: return
        self.zones.append(rectangle(kind,a,b)); self.compute()

    def draw_draft(self):
        self.canvas.delete('zone-draft')
        if not self.drag or self.geometry is None: return
        kind,a,b=self.drag; z=rectangle(kind,a,b)
        l,t,w,h=self.geometry; sx=w/self.model.width; sy=h/self.model.height
        color='#ec6464' if kind=='forbidden' else '#659eff'
        self.canvas.create_rectangle(l+z.x0*sx,t+z.y0*sy,l+(z.x1+1)*sx,t+(z.y1+1)*sy,
                                     outline=color,width=2,dash=(4,3),tags='zone-draft')

    def change_heading(self):
        if self.virtual and not self.live and not self.busy and not self.invalid:
            self.yaw=self.heading_choice.current()*ANGLE; self.compute()

    def draw(self):
        w,h=self.canvas.winfo_width(),self.canvas.winfo_height()
        if w<10 or h<10: return
        im=self.base.copy()
        layer=ImageDraw.Draw(im,'RGBA')
        for kind in ('priority','forbidden'):
            for z in self.zones:
                if z.kind!=kind: continue
                fill=(55,125,240,64) if kind=='priority' else (230,45,56,94)
                outline=(65,130,245,230) if kind=='priority' else (220,48,55,255)
                layer.rectangle((z.x0,z.y0,z.x1,z.y1),fill=fill,outline=outline)
        d=ImageDraw.Draw(im)
        if self.body and self.body.unknown: d.point(self.body.unknown,fill='#aa789c')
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
            if candidate.poses:
                self.draw_pose(d,xy,candidate.poses[-1],rw,rh,'#ffd055')
                if self.step is not None:
                    self.draw_pose(d,xy,candidate.poses[self.step],rw,rh,'#fa774f')
        if self.body:
            def edge(p): return (p[0]*rw/self.model.width,p[1]*rh/self.model.height)
            corners=[edge(p) for p in self.body.corners]
            d.line(corners+[corners[0]],fill='#f2ad50',width=2)
            d.line([edge(self.body.centre),edge(self.body.heading)],fill='#f2ad50',width=2)
            for name,p in self.body.sensors:
                x,y=edge(p); d.ellipse((x-3,y-3,x+3,y+3),fill='#2ce0cf' if name=='front' else '#ffd055')
        if self.start is not None:
            dot(self.start,'#35d9bd',4)
            if self.virtual: self.draw_pose(d,xy,(*self.start,self.yaw),rw,rh,'#35d9bd')
        self.photo=ImageTk.PhotoImage(im,master=self.window); self.geometry=l,t,rw,rh
        self.canvas.delete('all'); self.canvas.create_image(l,t,anchor='nw',image=self.photo); self.draw_draft()

    def draw_pose(self,d,xy,pose,rw,rh,color):
        x,y,yaw=pose; cx,cy=xy((x,y)); c,s=math.cos(yaw),math.sin(yaw)
        sx=rw/self.model.width/self.model.resolution
        sy=rh/self.model.height/self.model.resolution
        def p(u,v): return (cx+(u*c-v*s)*sx,cy-(u*s+v*c)*sy)
        a,b=AGV_LENGTH_M/2,AGV_WIDTH_M/2
        corners=[p(u,v) for u,v in ((a,b),(a,-b),(-a,-b),(-a,b))]
        d.line(corners+[corners[0]],fill=color,width=2)
        d.line([(cx,cy),p(a,0)],fill=color,width=2)

    def animate(self):
        c=self.selected()
        if not c or self.busy or self.live: return
        self.stop_animation(); self.step=0; self.advance()

    def advance(self):
        self.animation_id=None
        c=self.selected()
        if not c or self.step is None: return
        self.draw()
        if self.step<len(c.path)-1:
            self.step=min(len(c.path)-1,self.step+1)
            self.animation_id=self.window.after(60,self.advance)

    def stop_animation(self):
        if self.animation_id is not None:
            self.window.after_cancel(self.animation_id); self.animation_id=None
        self.step=None

    def close(self):
        self.stop_animation(); self.window.after_cancel(self.poll_id)
        self.window.destroy()
