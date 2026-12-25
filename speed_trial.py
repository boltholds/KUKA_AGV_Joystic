"""Read-only speed trial using existing ROS status samples.

Limits are references from the archived 600i-3-D templates, not an operating
permission. There is deliberately no command client or motion publisher here.
"""
import csv
import math
import time
import tkinter as tk
from tkinter import ttk, filedialog, messagebox

FACTSHEET_MIN = .1
FACTSHEET_MAX = 1.5
PLANNER_MAX = 2.0
DEFAULT_SCHEME = .8
MAX_SAMPLES = 100000

def finite(value):
    try:
        return type(value) in (int, float) and math.isfinite(value)
    except OverflowError:
        return False

class SpeedTrial:
    def __init__(self):
        self.rows = []
        self.target = FACTSHEET_MAX
        self.recording = False
        self.stop_reason = ""
        self.started = None
        self.gaps = 0
        self.peak = 0.

    def start(self, target, now):
        if self.recording or not finite(target) or not FACTSHEET_MIN <= target <= PLANNER_MAX:
            raise ValueError("Invalid reference or active recording")
        self.target = float(target)
        self.rows.clear()
        self.started = now
        self.gaps = 0
        self.peak = 0.
        self.stop_reason = ""
        self.recording = True

    def stop(self, reason="Запись завершена"):
        if self.recording:
            self.recording = False
            self.stop_reason = reason

    def observe(self, data, received, stamp, sequence, now):
        if not self.recording:
            return False
        if not all(finite(v) for v in (received, stamp, now)) or not 0 <= now-received <= .5 or received < self.started:
            return False
        v, w = data.get("fused_v"), data.get("fused_w")
        if not finite(v) or not finite(w) or type(sequence) is not int or sequence < 1:
            return False
        if self.rows:
            prev = self.rows[-1]
            if sequence <= prev[2] or stamp <= prev[1]:
                return False
            if sequence != prev[2]+1 or stamp-prev[1] > .35:
                self.gaps += 1
        self.rows.append((received-self.started, stamp, sequence, float(v), float(w), self.target))
        self.peak = max(self.peak, abs(v))
        if len(self.rows) >= MAX_SAMPLES:
            self.stop("Достигнут предел записи")
        return True

    def write_csv(self, file):
        writer = csv.writer(file)
        writer.writerow(("elapsed_s", "source_time_s", "sequence", "fused_v_mps", "fused_w_radps", "reference_mps"))
        writer.writerows(self.rows)

class SpeedTestDialog:
    def __init__(self, root):
        self.trial = SpeedTrial()
        self.window = tk.Toplevel(root)
        self.window.title("KUKA | Скоростной тест — измерение")
        self.window.geometry("600x365")
        self.window.protocol("WM_DELETE_WINDOW", self.close)
        panel = ttk.Frame(self.window, padding=16)
        panel.pack(fill="both", expand=True)
        ttk.Label(panel, text="KMP 600i-3-D-nL diffDrive", font=("Segoe UI", 13, "bold")).pack(anchor="w")
        ttk.Label(panel, text="Архив: factsheet 0.1–1.5 м/с · планировщик до 2.0 м/с\nСтандартная схема: 0.8 м/с. Это справочные значения.", wraplength=560).pack(anchor="w", pady=6)
        self.ref = tk.DoubleVar(value=FACTSHEET_MAX)
        self.ref_text = tk.StringVar()
        ttk.Label(panel, textvariable=self.ref_text).pack(anchor="w")
        self.slider = ttk.Scale(panel, from_=FACTSHEET_MIN, to=PLANNER_MAX,
                                variable=self.ref, command=self.update_ref)
        self.slider.pack(fill="x")
        self.result = tk.StringVar(value="Нет записи.")
        ttk.Label(panel, textvariable=self.result, wraplength=560).pack(anchor="w", pady=12)
        buttons = ttk.Frame(panel)
        buttons.pack(anchor="w")
        self.start_button = ttk.Button(buttons, text="Начать запись", command=self.start)
        self.start_button.pack(side="left")
        ttk.Button(buttons, text="Остановить запись", command=self.stop).pack(side="left", padx=5)
        ttk.Button(buttons, text="CSV…", command=self.save).pack(side="left")
        ttk.Label(panel, text="Только телеметрия fused_v / fused_w. Контрольное значение не передаётся роботу. Не является разрешением на движение или независимым измерением скорости.", wraplength=560).pack(anchor="w", pady=12)
        self.update_ref()
        self.timer = self.window.after(200, self.refresh)

    def update_ref(self, *_):
        target = round(self.ref.get(), 2)
        warning = " • выше factsheet" if target > FACTSHEET_MAX else ""
        self.ref_text.set(f"Контрольное значение: {target:.2f} м/с{warning}")

    def start(self):
        self.trial.start(round(self.ref.get(), 2), time.monotonic())
        self.slider.configure(state="disabled")
        self.start_button.configure(state="disabled")
        self.refresh_text()

    def stop(self, reason="Запись завершена"):
        self.trial.stop(reason)
        self.refresh_text()

    def observe(self, data, received, stamp, sequence, now):
        self.trial.observe(data, received, stamp, sequence, now)

    def refresh_text(self):
        t = self.trial
        if not t.recording:
            self.slider.configure(state="normal")
            self.start_button.configure(state="normal")
        if not t.rows:
            self.result.set((t.stop_reason or ("Ожидание свежей телеметрии…" if t.recording else "Нет записи.")))
            return
        current = t.rows[-1][3]
        stale = time.monotonic() - (t.started+t.rows[-1][0]) > .5
        self.result.set(f"{'Запись' if t.recording else t.stop_reason} · {len(t.rows)} отсчётов · разрывов: {t.gaps}\n"
                        f"Последняя скорость: {current:.3f} м/с{' (не свежая)' if stale else ''}\n"
                        f"Пиковая |v|: {t.peak:.3f} м/с · контрольное значение: {t.target:.2f} м/с")

    def refresh(self):
        self.refresh_text()
        self.timer = self.window.after(200, self.refresh)

    def save(self):
        if self.trial.recording:
            messagebox.showinfo("CSV", "Сначала остановите запись.", parent=self.window)
            return
        if not self.trial.rows:
            return
        path = filedialog.asksaveasfilename(parent=self.window, defaultextension=".csv",
                                            filetypes=[("CSV", "*.csv")])
        if path:
            try:
                with open(path, "w", newline="", encoding="utf-8") as file:
                    self.trial.write_csv(file)
            except OSError as exc:
                messagebox.showerror("CSV", str(exc), parent=self.window)

    def close(self):
        self.trial.stop("Окно закрыто")
        self.window.after_cancel(self.timer)
        self.window.destroy()
