"""Bounded read-only ROS telemetry traces; unavailable samples are not zeros."""
from collections import deque
from robot_shadow import number

class Dashboard:
    SPECS = (
        ("Battery", "battery", "percentage", "%", "#65d6b1"),
        ("Voltage", "battery", "voltage", "V", "#f3b568"),
        ("Linear velocity", "status", "fused_v", "m/s", "#65d6b1"),
        ("Angular velocity", "status", "fused_w", "rad/s", "#91b5fe"),
        ("Left wheel", "status", "left_speed", "raw", "#65d6b1"),
        ("Right wheel", "status", "right_speed", "raw", "#91b5fe"),
        ("Lift height", "status", "pod_height", "reported", "#f3b568"),
        ("Tray angle", "status", "pod_angle", "reported", "#d0a6fb"),
    )

    def __init__(self):
        self.reset()

    def reset(self):
        self.history={(t,k):deque(maxlen=300) for _,t,k,_,_ in self.SPECS}

    def observe(self, topic, data, at):
        for (_,t,k,_,_) in self.SPECS:
            if topic==t:
                value=number(data.get(k))
                self.history[t,k].append((at,value if value is not None and abs(value)<1e7 else None))

    def points(self, topic,key, now):
        return [(at,value) for at,value in self.history[topic,key] if 0<=now-at<=30]

    def value(self, topic,key,now):
        history=self.history[topic,key]
        if not history: return None
        at,val=history[-1]
        return val if 0<=now-at<=(2 if topic=="status" else 8) else None

    def draw(self, canvas,now):
        W=max(canvas.winfo_width(),10); H=max(canvas.winfo_height(),10)
        canvas.delete("all")
        height=H/len(self.SPECS)
        for i,(label,topic,key,unit,color) in enumerate(self.SPECS):
            y=i*height; value=self.value(topic,key,now)
            if i: canvas.create_line(8,y,W-8,y,fill="#293b4b")
            canvas.create_text(12,y+7,text=label,anchor="nw",fill="#a9bac9",font=("Segoe UI",9))
            canvas.create_text(W-12,y+7,text="—" if value is None else f"{value:.3g} {unit}",anchor="ne",fill=color if value is not None else "#718394",font=("Segoe UI",11,"bold"))
            points=self.points(topic,key,now)
            vals=[v for _,v in points if v is not None]
            top,bottom=y+27,y+height-7
            if len(vals)<2 or bottom<=top: continue
            lo,hi=min(vals),max(vals)
            if lo==hi: lo-=.01; hi+=.01
            seg=[]; previous=None
            for at,v in points:
                if v is None or (previous is not None and at-previous>(2 if topic=="status" else 8)):
                    if len(seg)>=4: canvas.create_line(*seg,fill=color,width=2)
                    seg=[]
                if v is not None: seg.extend((12+(W-24)*(at-now+30)/30,bottom-(bottom-top)*(v-lo)/(hi-lo)))
                previous=at
            if len(seg)>=4: canvas.create_line(*seg,fill=color,width=2)
