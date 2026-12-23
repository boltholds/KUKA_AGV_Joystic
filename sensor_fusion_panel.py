"""Offline-only Sensor Fusion diagnostics and simulation."""
import tkinter as tk
from tkinter import ttk, filedialog, messagebox
from sensor_fusion import diagnostics, load_recording, simulate

COLORS={"truth":"#aebaca","odom":"#f3b568","ekf":"#65d6b1"}


class SensorFusionDialog:
    def __init__(self, app):
        self.window=tk.Toplevel(app.root)
        self.window.title("KUKA | Sensor Fusion — offline")
        self.window.geometry("900x700")
        self.window.transient(app.root)
        self.window.grab_set()
        body=ttk.Frame(self.window,padding=10)
        body.pack(fill="both",expand=True)
        ttk.Label(body,text="Offline recording analysis · no robot commands").pack(anchor="w")
        tabs=ttk.Notebook(body)
        tabs.pack(fill="both",expand=True,pady=8)
        report=ttk.Frame(tabs,padding=8)
        demo=ttk.Frame(tabs,padding=8)
        tabs.add(report,text="Recorded telemetry")
        tabs.add(demo,text="Synthetic EKF")
        ttk.Button(report,text="Open JSONL / JSONL.GZ…",command=self.load).pack(anchor="w")
        self.report=tk.Text(report,wrap="word",state="disabled")
        self.report.pack(fill="both",expand=True,pady=8)
        self.set_report("Load a recording from the KUKA sensor fusion recorder.")
        ttk.Label(demo,text="Synthetic ground truth and independent artificial pose fixes. Not a real robot result.").pack(anchor="w")
        self.canvas=tk.Canvas(demo,bg="#111e29",highlightthickness=0)
        self.canvas.pack(fill="both",expand=True,pady=8)
        self.traces,self.rmse,ok,bad,self.P=simulate()
        ttk.Label(demo,text=f"Illustrative XY RMSE · odometry {self.rmse['odom']:.3f} m · EKF {self.rmse['ekf']:.3f} m · corrections {ok} accepted / {bad} rejected").pack(anchor="w")
        self.canvas.bind("<Configure>",self.draw)
        ttk.Button(body,text="Close",command=self.window.destroy).pack(anchor="e")

    def set_report(self,text):
        self.report.config(state="normal")
        self.report.delete("1.0","end")
        self.report.insert("1.0",text)
        self.report.config(state="disabled")

    def load(self):
        path=filedialog.askopenfilename(parent=self.window,filetypes=[("Sensor recordings","*.jsonl *.gz"),("All files","*")])
        if not path:
            return
        try:
            r=diagnostics(load_recording(path))
            lines=["Recorded telemetry — source timestamps (receive time for unstamped ext only)"]
            for k,t in r["timing"].items():
                age="unstamped" if t["age_ms"] is None else f"age median/p95 {t['age_ms']:.2f} / {t['age_p95_ms']:.2f} ms"
                lines.append(f"{k}: {r['counts'][k]} samples · {t['hz']:.2f} Hz · jitter {t['jitter_ms']:.2f} ms · {age} · nonpositive intervals {t['nonpositive_intervals']}")
            lines.extend(["",f"Exact timestamp matches: {r['matched']}",
                          *[f"Identical {k}: {n}/{r['matched']}" for k,n in r["duplicate"].items()],
                          "",f"Gyro mean: {r['gyro_mean']}",f"Gyro sample SD: {r['gyro_std']}",
                          f"Gyro sample covariance:\n{r['gyro_cov']}",
                          f"Acceleration mean (source units): {r['accel_mean']}",
                          f"Acceleration SD (source units): {r['accel_std']}",
                          f"Odometry XY extent: {r['odom_extent']:.6f} m",
                          f"Localizer XY extent: {r['localizer_extent']:.6f} m",
                          f"Localizer yaw extent: {r['localizer_yaw_extent']:.6f} rad",
                          f"Map ID / quality / FPS: {dict(r['quality'])}",
                          f"Match / confidence / source: {dict(r['extra'])}",
                          "", "No independent pose fixes verified. No EKF fit to this recording.",
                          "Stationary noise is not a dynamic model. Zero variance is not proof of accuracy."])
            self.set_report("\n".join(lines))
        except (ValueError,TypeError,KeyError,OSError,OverflowError,RecursionError) as exc:
            self.set_report("Recording invalid or unsupported.")
            messagebox.showerror("Sensor Fusion",str(exc),parent=self.window)

    def draw(self,event=None):
        c=self.canvas
        c.delete("all")
        w,h=c.winfo_width(),c.winfo_height()
        if w<100 or h<100:return
        x0=min(v[:,0].min() for v in self.traces.values())
        x1=max(v[:,0].max() for v in self.traces.values())
        y0=min(v[:,1].min() for v in self.traces.values())
        y1=max(v[:,1].max() for v in self.traces.values())
        scale=min((w-80)/max(x1-x0,.1),(h-80)/max(y1-y0,.1))
        for key,v in self.traces.items():
            pts=[a for x,y,_ in v for a in (w/2+(x-(x0+x1)/2)*scale,h/2-(y-(y0+y1)/2)*scale)]
            c.create_line(*pts,fill=COLORS[key],width=2)
        for i,k in enumerate(COLORS):
            c.create_text(15,15+i*19,text=k,fill=COLORS[k],anchor="nw")
        c.create_line(15,h-20,15+scale,h-20,fill="#aebaca")
        c.create_text(15+scale/2,h-27,text="1 m",fill="#aebaca",anchor="s")
