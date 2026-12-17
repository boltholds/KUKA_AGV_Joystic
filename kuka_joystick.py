"""KUKA joystick prototype. MQTT is subscription-only; motion is simulated."""
import json
import math
import queue
import time
import tkinter as tk
from tkinter import ttk

NS = "uagv/v2/kuka/"
TOPICS = ("connection", "state", "visualization", "factsheet")

def axes(x, y):
    length = max(1.0, math.hypot(x, y))
    return x / length, y / length

def step(pose, v, w, dt):
    x, y, a = pose
    mid = a + w * dt / 2
    return (x + v * math.cos(mid) * dt, y + v * math.sin(mid) * dt,
            (a + w * dt + math.pi) % (2 * math.pi) - math.pi)

class App:
    def __init__(self, root):
        self.root = root
        root.title("KUKA Lab | Joystick simulator")
        root.geometry("1000x670")
        root.minsize(850, 600)
        root.configure(bg="#101820")
        self.bg, self.panel, self.fg, self.accent = "#101820", "#1a2734", "#e7eef6", "#65d6b1"
        style = ttk.Style(root)
        style.theme_use("clam")
        style.configure("TButton", padding=8)
        style.configure("TEntry", padding=5)
        self.client = None
        self.events = queue.Queue(maxsize=256)
        self.generation = 0
        self.messages = {}
        self.keys = set()
        self.drag = False
        self.xy = (0., 0.)
        self.pose = (0., 0., 0.)
        self.path = [(0., 0.)]
        self.last = time.monotonic()
        self.max_v = tk.DoubleVar(value=.2)
        self.max_w = tk.DoubleVar(value=.5)
        self.status = tk.StringVar(value="Disconnected")
        self.host = tk.StringVar(value="127.0.0.1")
        self.serial = tk.StringVar(value="")
        self.user = tk.StringVar()
        self.password = tk.StringVar()
        top = tk.Frame(root,bg=self.bg)
        top.pack(fill="x",padx=20,pady=(15,5))
        self.label(top,"KUKA LAB",self.bg,19).pack(side="left")
        self.label(top,"SIMULATION ONLY  •  MQTT READ ONLY",self.bg,11,self.accent).pack(side="right")
        cfg = tk.Frame(root,bg=self.panel)
        cfg.pack(fill="x",padx=20,pady=8,ipady=8)
        for i,(name,var,width) in enumerate((("Broker",self.host,17),("Serial",self.serial,13),("User (optional)",self.user,13),("Password",self.password,13))):
            self.label(cfg,name,self.panel,10).grid(row=0,column=i,padx=8,sticky="w")
            ttk.Entry(cfg,textvariable=var,width=width,show="*" if i==3 else "").grid(row=1,column=i,padx=8,sticky="ew")
        ttk.Button(cfg,text="Connect / subscribe",command=self.connect).grid(row=1,column=4,padx=8)
        ttk.Button(cfg,text="Disconnect",command=self.disconnect).grid(row=1,column=5,padx=8)
        body = tk.Frame(root,bg=self.bg); body.pack(fill="both",expand=True,padx=20,pady=8)
        left = tk.Frame(body,bg=self.panel); left.pack(side="left",fill="both",expand=True,padx=(0,8))
        right = tk.Frame(body,bg=self.panel); right.pack(side="right",fill="both",expand=True,padx=(8,0))
        self.label(left,"Virtual joystick",self.panel,15).pack(pady=(12,3))
        self.label(left,"Hold SPACE + WASD, or drag the pad",self.panel,10).pack()
        self.pad = tk.Canvas(left,width=270,height=250,bg=self.panel,highlightthickness=0)
        self.pad.pack(pady=5)
        self.pad.bind("<ButtonPress-1>",self.press)
        self.pad.bind("<B1-Motion>",self.move)
        root.bind("<ButtonRelease-1>",self.release)
        self.pad.bind("<Leave>",lambda e:self.release(e))
        self.value = self.label(left,"",self.panel,12,self.accent); self.value.pack()
        for name,var,minv,maxv in (("Sim linear (m/s)",self.max_v,.05,.3),("Sim angular (rad/s)",self.max_w,.1,.8)):
            self.label(left,name,self.panel,10).pack()
            tk.Scale(left,from_=minv,to=maxv,resolution=.05,orient="horizontal",variable=var,bg=self.panel,fg=self.fg,highlightthickness=0,length=200).pack()
        ttk.Button(left,text="Reset simulation / center",command=self.reset).pack(pady=6)
        self.label(right,"Simulated trajectory — not robot pose",self.panel,14).pack(pady=(12,5))
        self.map = tk.Canvas(right,width=410,height=225,bg="#111e29",highlightthickness=0)
        self.map.pack(fill="both",expand=True,padx=10,pady=5)
        self.label(right,"VDA 5050 telemetry",self.panel,13).pack(anchor="w",padx=10)
        tk.Label(right,textvariable=self.status,bg=self.panel,fg=self.accent,anchor="w").pack(fill="x",padx=10)
        self.telemetry = tk.Label(right,bg=self.panel,fg=self.fg,justify="left",anchor="nw",font=("Consolas",10),wraplength=390)
        self.telemetry.pack(fill="x",padx=10,pady=(5,12))
        root.bind("<KeyPress>",self.keydown)
        root.bind("<KeyRelease>",self.keyup)
        root.bind("<FocusOut>",lambda e:self.clear_input() if e.widget is root else None)
        root.protocol("WM_DELETE_WINDOW",self.close)
        self.tick()

    def label(self,parent,text,bg,size,fg=None):
        return tk.Label(parent,text=text,bg=bg,fg=fg or self.fg,font=("Segoe UI",size))

    def clear_input(self):
        self.keys.clear(); self.drag=False; self.xy=(0.,0.)
    def reset(self):
        self.clear_input(); self.pose=(0.,0.,0.); self.path=[(0.,0.)]
    def press(self,e):
        self.pad.focus_set(); self.drag=True; self.move(e)
    def move(self,e):
        if self.drag: self.xy=axes((e.x-135)/95,(125-e.y)/95)
    def release(self,e=None):
        self.drag=False; self.xy=(0.,0.)
    def keydown(self,e):
        if isinstance(e.widget,(tk.Entry,ttk.Entry)): return
        if e.keysym=="Escape": self.clear_input(); return
        self.keys.add(e.keysym.lower())
    def keyup(self,e): self.keys.discard(e.keysym.lower())
    def input_axes(self):
        if self.drag: return self.xy
        if "space" not in self.keys: return 0.,0.
        return axes(float("d" in self.keys)-float("a" in self.keys),
                    float("w" in self.keys)-float("s" in self.keys))
    def offer(self,g,kind,payload):
        try: self.events.put_nowait((g,kind,payload))
        except queue.Full: pass
    def connect(self):
        self.disconnect()
        try:
            import paho.mqtt.client as mqtt
            host=self.host.get().strip()
            serial=self.serial.get().strip()
            if not host or not serial.isdecimal(): raise ValueError("Check host and serial")
            g=self.generation
            client=mqtt.Client(mqtt.CallbackAPIVersion.VERSION2,protocol=mqtt.MQTTv311)
            if self.user.get(): client.username_pw_set(self.user.get(),self.password.get())
            prefix=NS+serial+"/"
            def on_connect(c,u,flags,reason,properties):
                if reason.is_failure:
                    self.offer(g,"status",f"Connection rejected: {reason}"); return
                c.subscribe([(prefix+t,0) for t in TOPICS])
                self.offer(g,"status","Broker connected — read only")
            def on_disconnect(c,u,flags,reason,properties):
                self.offer(g,"status",f"Disconnected: {reason}")
            def on_message(c,u,m):
                if len(m.payload)>2_000_000: return
                try: data=json.loads(m.payload)
                except (ValueError,UnicodeError): return
                if isinstance(data,dict):
                    self.offer(g,"message",(m.topic.rsplit("/",1)[-1],data,m.retain,time.monotonic()))
            client.on_connect=on_connect
            client.on_disconnect=on_disconnect
            client.on_message=on_message
            client.on_connect_fail=lambda c,u:self.offer(g,"status","Broker unavailable — retrying")
            self.client=client
            self.status.set("Connecting…")
            client.connect_async(host,1883,keepalive=20)
            client.loop_start()
        except Exception as exc:
            self.status.set(str(exc))
    def disconnect(self):
        self.generation+=1
        if self.client:
            self.client.disconnect()
            self.client.loop_stop()
            self.client=None
        self.messages.clear()
        self.status.set("Disconnected")
    def close(self):
        self.disconnect()
        self.root.destroy()
    def tick(self):
        now=time.monotonic(); dt=min(now-self.last,.1); self.last=now
        for _ in range(100):
            try: g,k,v=self.events.get_nowait()
            except queue.Empty: break
            if g!=self.generation: continue
            if k=="status": self.status.set(v)
            else: self.messages[v[0]]=v[1:]
        x,y=self.input_axes()
        v=y*self.max_v.get(); w=-x*self.max_w.get()
        self.pose=step(self.pose,v,w,dt)
        if math.hypot(self.pose[0]-self.path[-1][0],self.pose[1]-self.path[-1][1])>.015:
            self.path.append(self.pose[:2]); self.path=self.path[-1500:]
        self.pad.delete("all")
        for r in (95,60,30):
            self.pad.create_oval(135-r,125-r,135+r,125+r,outline="#41556b")
        self.pad.create_line(40,125,230,125,fill="#41556b")
        self.pad.create_line(135,30,135,220,fill="#41556b")
        px,py=135+95*x,125-95*y
        self.pad.create_oval(px-19,py-19,px+19,py+19,fill=self.accent,outline="")
        self.value.config(text=f"SIM   v {v:+.2f} m/s   ω {w:+.2f} rad/s")
        c=self.map; c.delete("all")
        W,H=max(c.winfo_width(),10),max(c.winfo_height(),10)
        X,Y,A=self.pose
        scale=70
        def p(a,b): return W/2+(a-X)*scale,H/2-(b-Y)*scale
        for i in range(math.floor(X-W/(2*scale))-1,math.ceil(X+W/(2*scale))+1):
            xx,_=p(i,Y); c.create_line(xx,0,xx,H,fill="#293b4b")
        for i in range(math.floor(Y-H/(2*scale))-1,math.ceil(Y+H/(2*scale))+1):
            _,yy=p(X,i); c.create_line(0,yy,W,yy,fill="#293b4b")
        if len(self.path)>1: c.create_line(*[coord for xy in self.path for coord in p(*xy)],fill=self.accent,width=2)
        cx,cy=p(X,Y)
        pts=[]
        for a,b in ((.30,0),(-.21,.17),(-.21,-.17)):
            pts.extend((cx+(a*math.cos(A)-b*math.sin(A))*scale,cy-(a*math.sin(A)+b*math.cos(A))*scale))
        c.create_polygon(*pts,fill="#f3b568",outline="")
        c.create_text(10,10,text=f"SIM  x={X:.2f}   y={Y:.2f}   θ={A:.2f}",anchor="nw",fill=self.fg)
        lines=[]
        for t in ("connection","state","visualization","factsheet"):
            if t not in self.messages:
                lines.append(f"{t}: no data"); continue
            d,r,ts=self.messages[t]
            label="retained" if r else f"received {now-ts:.0f}s ago"
            if t=="connection": lines.append(f"{t}: {d.get('connectionState','?')} ({label})")
            elif t=="state":
                lines.append(f"state: {d.get('operatingMode','?')} ({label})")
                battery=d.get("batteryState") or {}
                if isinstance(battery,dict): lines.append(f"battery: {battery.get('batteryCharge','?')}%  driving: {d.get('driving','?')}")
                errors=d.get('errors')
                lines.append(f"errors: {len(errors) if isinstance(errors,list) else '?'}")
            else: lines.append(f"{t}: {label}")
        self.telemetry.config(text="\n".join(lines))
        self.root.after(50,self.tick)

if __name__=="__main__":
    import sys
    if "--self-test" in sys.argv:
        assert axes(0,0)==(0,0)
        assert abs(math.hypot(*axes(1,1))-1)<1e-9
        assert step((0,0,0),0,0,.1)==(0,0,0)
        assert abs(step((0,0,0),.2,0,1)[0]-.2)<1e-9
        print("Simulation checks passed.")
    else:
        App(tk.Tk())
        tk.mainloop()
