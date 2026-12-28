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
from survey_trajectory import segments, route_stats, arrow_samples, Playback, DockPreview, same_pose, Itinerary


class SurveyFrontierDialog:
    def __init__(self,parent,snapshot,source=None):
        self.source=source; self.live=source is not None
        self.refresh_at=time.monotonic()+2.
        self.zones=[]; self.drag=None; self.itinerary=Itinerary()
        self.load_snapshot(snapshot)
        self.report=None; self.busy=False; self.playback=None; self.frame=None; self.mission=None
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
        self.stop_sim=ttk.Button(bar,text='Стоп',command=self.cancel_playback,state='disabled'); self.stop_sim.pack(side='left',padx=4)
        zonebar=ttk.Frame(self.window,padding=(8,0,8,2)); zonebar.pack(fill='x')
        self.mode=tk.StringVar(value='start')
        self.zone_controls=[]
        for label,value in (('Старт','start'),('Приоритет','priority'),('Запрет исследования','forbidden')):
            b=ttk.Radiobutton(zonebar,text=label,value=value,variable=self.mode,command=self.cancel_drag)
            b.pack(side='left',padx=(0,8)); self.zone_controls.append(b)
        self.undo_zone=ttk.Button(zonebar,text='Отменить зону',command=self.remove_zone); self.undo_zone.pack(side='left',padx=4)
        self.clear_zones=ttk.Button(zonebar,text='Очистить зоны',command=self.remove_all_zones); self.clear_zones.pack(side='left')
        dockbar=ttk.Frame(self.window,padding=(8,0,8,2)); dockbar.pack(fill='x')
        self.dock_mode=tk.BooleanVar(value=False)
        self.dock_check=ttk.Checkbutton(dockbar,text='Старт с зарядки (условно)',variable=self.dock_mode,command=self.select)
        self.dock_check.pack(side='left')
        self.handoff_button=ttk.Button(dockbar,text='Условно перенести к выходу',command=self.confirm_handoff,state='disabled')
        self.handoff_button.pack(side='left',padx=8)
        self.next_button=ttk.Button(dockbar,text='Следующая цель',command=self.next_goal,state='disabled')
        self.next_button.pack(side='left',padx=4)
        self.status=tk.StringVar(value='')
        ttk.Label(self.window,textvariable=self.status,wraplength=900,padding=8).pack(fill='x')
        self.route_info=tk.StringVar(value='')
        ttk.Label(self.window,textvariable=self.route_info,wraplength=900,padding=(8,0,8,4)).pack(fill='x')
        self.canvas=tk.Canvas(self.window,bg='#111e29',highlightthickness=0); self.canvas.pack(fill='both',expand=True)
        self.canvas.bind('<Configure>',lambda e:self.draw()); self.canvas.bind('<Button-1>',self.click)
        self.canvas.bind('<B1-Motion>',self.drag_move); self.canvas.bind('<ButtonRelease-1>',self.drag_end)
        ttk.Label(self.window,text='Синий — вперёд; сиреневый — назад; оранжевый круг — разворот; зелёный — пройдено в симуляции. Стрелки показывают направление перемещения.\nНа остановленном снимке: клик — старт, перетаскивание — зона. Синяя заливка — приоритет, красная — запрет, бирюзовый — фронтиры.\nСледующая цель — из конца пройденного этапа. Смена зон или старта сбрасывает цепочку. Снимок не расширяется; команды роботу не отправляются.',padding=8,wraplength=950).pack(fill='x')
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

    def compute(self,preserve=False):
        if self.busy: return
        if not preserve: self.itinerary=Itinerary()
        self.stop_animation(); self.busy=True; self.report=None
        self.choice.configure(values=()); self.choice.set(''); self.sim.configure(state='disabled'); self.reset_button.configure(state='disabled'); self.heading_choice.configure(state='disabled')
        self.update_zone_controls()
        self.status.set(f'Снимок {self.revision[0]} · поиск SE(2) …'); self.draw()
        model,start,yaw,zones=self.model,self.start,self.yaw,tuple(self.zones)
        excluded=self.itinerary.excluded
        def run():
            try:
                priority,forbidden=masks(model,zones)
                self.events.put((plan_se2(model,start,yaw,priority=priority,forbidden=forbidden,rank_gain=True,excluded_clusters=excluded,require_translation=bool(excluded)),None))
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
            mode=f'Этап {len(self.itinerary.legs)+1}' if self.itinerary.legs else ('Живой предпросмотр' if self.live else ('Условный старт' if self.virtual else 'Записанная поза SLAM'))
            priority_count=sum(z.kind=='priority' for z in self.zones)
            forbidden_count=sum(z.kind=='forbidden' for z in self.zones)
            self.status.set(mode+f' · снимок {self.revision[0]} · {report.status} · фронтиров {len(report.clusters)} · тонких клеток исключено {report.thin_rejected} · целей {len(report.candidates)} · SE(2) · состояний {report.expanded} · угол старта {math.degrees(self.yaw)%360:.1f}°'+(f' · путь {candidate.length_m:.2f} м · поворотов {candidate.turns} · граница {candidate.frontier_m:.2f} м · соседних неизвестных {candidate.gain_cells}' if candidate else '')+(f' · под записанным корпусом неизвестно {len(self.body.unknown)}, занято {self.body.occupied}' if self.body else '')+f' · зоны: приоритет {priority_count}, запрет {forbidden_count}'+(' · приоритетных целей пока нет' if priority_count and not any(c.priority for c in report.candidates) else ''))
        self.reset_button.configure(state='disabled' if self.live or self.busy or self.invalid else 'normal')
        self.heading_choice.configure(state='readonly' if self.virtual and not self.itinerary.legs and not self.live and not self.busy and not self.invalid else 'disabled')
        self.sim.configure(state='normal' if not self.live and not self.invalid and candidate and len(candidate.path)>1 else 'disabled')
        self.update_zone_controls(); self.draw()

    def reset(self):
        if not self.busy and not self.live and not self.invalid:
            self.virtual=False; self.start=self.recorded_start; self.yaw=self.recorded_yaw; self.compute()

    def editable(self):
        return not self.live and not self.busy and not self.invalid

    def update_zone_controls(self):
        ok=self.editable()
        self.dock_check.configure(state='normal' if ok and not self.itinerary.legs and self.recorded_start is not None else 'disabled')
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
        if self.virtual and not self.itinerary.legs and not self.live and not self.busy and not self.invalid:
            self.yaw=self.heading_choice.current()*ANGLE; self.compute()

    def dock_enabled(self):
        return self.dock_mode.get() and not self.itinerary.legs and not self.live and not self.invalid and self.recorded_start is not None

    def dock_gap(self,poses):
        return self.dock_enabled() and not same_pose((*self.recorded_start,self.recorded_yaw),poses[0])

    def draw_history(self,screen):
        for i,leg in enumerate(self.itinerary.legs,1):
            points=[screen(p) for p in leg.poses]
            if len(points)>1:
                self.canvas.create_line(*[v for p in points for v in p],fill='#169877',width=4,joinstyle='round')
            x,y=points[-1]
            self.canvas.create_oval(x-5,y-5,x+5,y+5,fill='#169877',outline='white')
            self.map_label((x,y),str(i),'#66ebc2',1)
        if self.itinerary.dock_gap and self.recorded_start is not None:
            a=screen(self.recorded_start); b=screen(self.itinerary.legs[0].poses[0])
            self.canvas.create_line(*a,*b,fill='#f2ad50',width=2,dash=(5,6))
            self.map_label(a,'ЗАРЯДКА (УСЛ.)','#f2ad50',1)
            self.map_label(b,'ВЫХОД (УСЛ.)','#f2ad50',-1)

    def history_info(self):
        if not self.itinerary.legs: return ''
        f,b,t=self.itinerary.totals(self.model.resolution)
        return f' · сохранено этапов {len(self.itinerary.legs)} · суммарно {f+b:.2f} м, {t:.0f}° · карта неизменна, новых наблюдений 0'+(' · распарковка не рассчитана' if self.itinerary.dock_gap else '')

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
        if candidate and candidate.poses:
            self.draw_pose(d,xy,candidate.poses[-1],rw,rh,'#ffd055')
            dot(candidate.goal,'#ffd055',5)
        self.photo=ImageTk.PhotoImage(im,master=self.window); self.geometry=l,t,rw,rh
        self.canvas.delete('all'); self.canvas.create_image(l,t,anchor='nw',image=self.photo)
        def screen(p):
            x,y=xy(p); return l+x,t+y
        self.draw_history(screen)
        if candidate and candidate.poses:
            self.draw_trajectory(candidate,screen,rw,rh)
        elif self.start is not None:
            self.map_label(screen(self.start),'СТАРТ','#35d9bd',-1)
            self.route_info.set('Зарядка: нет маршрута с записанной позы. Выберите условный выход в наблюдавшейся свободной области.' if self.dock_enabled() else ('Нет следующих достижимых целей на снимке' if self.itinerary.legs else 'Нет выбранной траектории'))
        else:
            self.route_info.set('')
        self.route_info.set(self.route_info.get()+self.history_info())
        self.draw_draft()

    def map_label(self,point,label,color,side=1):
        x,y=point
        anchor='sw' if side<0 else 'nw'
        px=max(4,min(self.canvas.winfo_width()-100,x+9))
        py=max(22,min(self.canvas.winfo_height()-22,y+side*12))
        item=self.canvas.create_text(px,py,text=label,anchor=anchor,fill=color,font=('Segoe UI',10,'bold'))
        box=self.canvas.bbox(item)
        if box:
            a,b,c,d=box
            bg=self.canvas.create_rectangle(a-3,b-2,c+3,d+2,fill='#14212e',outline='')
            self.canvas.tag_lower(bg,item)

    def draw_trajectory(self,candidate,screen,rw,rh):
        poses=candidate.poses; canvas=self.canvas
        parts=segments(poses)
        palette={'forward':'#1675e8','reverse':'#a44ae7'}
        gap=self.dock_gap(poses)
        if gap:
            dock=screen(self.recorded_start); exit_point=screen(poses[0])
            canvas.create_line(*dock,*exit_point,fill='#f2ad50',width=2,dash=(5,6))
            self.map_label(((dock[0]+exit_point[0])/2,(dock[1]+exit_point[1])/2),'РАЗРЫВ · НЕТ ПУТИ','#f2ad50',-1)
        # Display exactly the existing path, not a smoothed/shortcut route.
        for part in parts:
            if part.kind not in palette: continue
            pts=[screen(p) for p in poses[part.first:part.last+1]]
            coords=[v for p in pts for v in p]
            canvas.create_line(*coords,fill='#132433',width=8,capstyle='round',joinstyle='round')
            canvas.create_line(*coords,fill=palette[part.kind],width=5,capstyle='round',joinstyle='round')
        if self.frame is not None and not (self.mission and self.mission.waiting):
            pts=[screen(p) for p in poses[:self.frame.segment+1]]+[screen(self.frame.pose)]
            if len(pts)>1:
                canvas.create_line(*[v for p in pts for v in p],fill='#169877',width=3,capstyle='round')
        for part in parts:
            if part.kind in palette:
                pts=[screen(p) for p in poses[part.first:part.last+1]]
                for x,y,ux,uy in arrow_samples(pts):
                    canvas.create_polygon(x+5*ux,y+5*uy,x-6*ux-5*uy,y-6*uy+5*ux,
                                          x-6*ux+5*uy,y-6*uy-5*ux,fill='white',outline='#14212e')
            else:
                x,y=screen(poses[part.first])
                canvas.create_oval(x-8,y-8,x+8,y+8,outline='#14212e',width=5)
                canvas.create_oval(x-8,y-8,x+8,y+8,outline='#ffae48',width=3)
                self.map_label((x,y),('↺' if part.kind=='left' else '↻')+f' {abs(math.degrees(part.angle_rad)):.0f}°','#ffae48',-1)
        start,goal=screen(poses[0]),screen(poses[-1])
        for (x,y),color in ((start,'#35d9bd'),(goal,'#ffd055')):
            canvas.create_oval(x-6,y-6,x+6,y+6,outline='#14212e',fill=color,width=2)
        start_label='ВЫХОД (УСЛ.)' if gap else ('ЗАРЯДКА (УСЛ.)' if self.dock_enabled() else ('СТАРТ ЭТАПА' if self.itinerary.legs else ('СТАРТ (УСЛ.)' if self.virtual else 'СТАРТ SLAM')))
        self.map_label(start,start_label,'#35d9bd',-1)
        self.map_label(goal,'ЦЕЛЬ','#ffd055',1)
        if gap:
            self.map_label(screen(self.recorded_start),'ЗАРЯДКА (УСЛ.)','#f2ad50',1)
        elif self.virtual and not self.itinerary.legs and not self.dock_enabled() and self.recorded_start is not None and math.dist(screen(self.recorded_start),start)>20:
            self.map_label(screen(self.recorded_start),'ПОЗА ЗАПИСИ','#f2ad50',1)
        forward,reverse,angle=route_stats(parts,self.model.resolution)
        suffix=''
        if self.frame is not None:
            x,y,yaw=self.frame.pose; cx,cy=screen(self.frame.pose)
            sx=rw/self.model.width/self.model.resolution; sy=rh/self.model.height/self.model.resolution
            co,si=math.cos(yaw),math.sin(yaw)
            def p(u,v): return (cx+(u*co-v*si)*sx,cy-(u*si+v*co)*sy)
            a,b=AGV_LENGTH_M/2,AGV_WIDTH_M/2
            corners=[p(u,v) for u,v in ((a,b),(a,-b),(-a,-b),(-a,b))]
            canvas.create_polygon(*[v for pt in corners for v in pt],fill='#223a49',outline='#52e5b3',width=2)
            canvas.create_line(cx,cy,*p(a,0),fill='#52e5b3',width=3,arrow='last')
            suffix=f' · Воспроизведение {self.frame.progress*100:.0f}% · угол {math.degrees(yaw)%360:.1f}°'
            if self.frame.finished: suffix+=' · цель достигнута в симуляции'
            if self.mission and self.mission.waiting: suffix=' · ожидание условного переноса; движения нет'
        if gap:
            suffix+=' · распарковка не рассчитана; пунктир — разрыв, не маршрут'
        self.route_info.set(f'Вперёд {forward:.2f} м · назад {reverse:.2f} м · суммарный разворот {angle:.0f}°'+suffix)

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
        if not c or not c.poses or self.busy or self.live or self.invalid: return
        a=c.poses[0]
        if a[:2]!=self.start or abs((a[2]-self.yaw+math.pi)%math.tau-math.pi)>1e-8:
            self.status.set('Траектория не соответствует выбранному старту; пересчитайте маршрут.'); return
        self.stop_animation()
        if self.dock_enabled():
            self.mission=DockPreview((*self.recorded_start,self.recorded_yaw),c.poses,self.model.resolution)
            self.playback=self.mission.playback
            self.frame=self.mission.at(0)
        else:
            self.playback=Playback(c.poses,self.model.resolution)
            self.frame=self.playback.at(0)
        self.stop_sim.configure(state='normal')
        if self.mission and self.mission.waiting:
            self.handoff_button.configure(state='normal')
            self.draw()
            return
        self.begin_playback()

    def confirm_handoff(self):
        if not self.mission or not self.mission.waiting or not self.editable(): return
        self.frame=self.mission.handoff()
        self.handoff_button.configure(state='disabled')
        self.begin_playback()

    def begin_playback(self):
        self.draw()
        self.play_started=time.monotonic()
        self.animation_id=self.window.after(40,self.advance)

    def advance(self):
        self.animation_id=None
        if self.playback is None or (self.mission and self.mission.waiting): return
        self.frame=self.playback.at(time.monotonic()-self.play_started)
        self.draw()
        if not self.frame.finished:
            self.animation_id=self.window.after(40,self.advance)
        else:
            self.stop_sim.configure(state='disabled')
            self.next_button.configure(state='normal')

    def next_goal(self):
        if not self.editable() or not self.frame or not self.frame.finished: return
        candidate=self.selected()
        if candidate is None: return
        try:
            self.itinerary.append(candidate,self.frame,dock_gap=self.dock_gap(candidate.poses))
        except ValueError as exc:
            self.status.set(str(exc)); return
        self.start=self.itinerary.pose[:2]; self.yaw=self.itinerary.pose[2]
        self.virtual=True
        self.heading_choice.current(round(self.yaw/ANGLE)%8)
        self.compute(preserve=True)

    def stop_animation(self):
        if self.animation_id is not None:
            self.window.after_cancel(self.animation_id); self.animation_id=None
        self.playback=None; self.frame=None; self.mission=None
        self.handoff_button.configure(state='disabled')
        self.next_button.configure(state='disabled')
        self.stop_sim.configure(state='disabled')

    def cancel_playback(self):
        self.stop_animation(); self.draw()

    def close(self):
        self.stop_animation(); self.window.after_cancel(self.poll_id)
        self.window.destroy()
