"""Read-only charging station observation. No service calls or motion output."""
import math
import time

FIELDS = {
    "status": ("cs_isconnection", "charge_arm_state", "chargestation_math",
               "battery_loop_current", "error_type", "error_code", "raw_error_code",
               "emergency_on", "touch_edge_on", "amr_pause", "safety_plc_state",
               "localizer_normal"),
    "battery": ("charge_station_status", "charge_status", "voltage", "percentage"),
    "app_running_status": ("current_map", "error_level"),
    "localizer_pose": ("map_id", "kuka_localizer_pose_quality", "fps"),
}
# Display age limits mirror the bench snapshot for status and battery.
AGE_LIMIT = {"status": .5, "battery": 8., "app_running_status": 10., "localizer_pose": 5.}


def snapshot(messages, now, connected):
    """Distinguish station contact from charging activity; never grant motion."""
    values = {}
    lines = []
    for kind, fields in FIELDS.items():
        data, stamp = messages.get(kind, ({}, None)) if connected else ({}, None)
        age = now - stamp if isinstance(stamp, (int, float)) else math.inf
        fresh = math.isfinite(age) and 0 <= age <= AGE_LIMIT[kind] and isinstance(data, dict)
        lines.append("/" + kind + (f" — {age:.2f} с назад" if fresh else " — нет свежих данных"))
        for key in fields:
            value = data.get(key) if fresh else None
            values[key] = value
            lines.append(f"    {key}: {value if value is not None else '—'}")
    contacts = (values["cs_isconnection"], values["charge_station_status"])
    if any(type(v) is not int or v not in (0, 1) for v in contacts):
        state = "Контакт со станцией не подтверждён: нет свежих или однозначных данных."
    elif contacts == (1, 1):
        state = "Робот сообщает соединение с зарядной станцией."
    elif contacts == (0, 0):
        state = "Оба поля сообщают отсутствие контакта. Это не допуск к движению."
    else:
        state = "Показания контакта расходятся — состояние станции не подтверждено."
    if values["charge_status"] == 0:
        state += "\ncharge_status=0 сам по себе не означает выход со станции."
    voltage = values["voltage"]
    if type(voltage) in (int, float) and math.isfinite(voltage) and not 48 <= voltage <= 50:
        state += "\nНапряжение вне текущего стендового диапазона 48–50 В."
    return state, "\n".join(lines)


class UndockDialog:
    def __init__(self, app):
        import tkinter as tk
        from tkinter import ttk
        self.app = app
        self.window = tk.Toplevel(app.root)
        self.window.title("KUKA | Распарковка — наблюдение")
        self.window.geometry("740x680")
        self.window.minsize(520, 400)
        self.window.transient(app.root)
        self.window.protocol("WM_DELETE_WINDOW", self.close)
        self.state = tk.StringVar()
        ttk.Label(self.window, textvariable=self.state, wraplength=500,
                  justify="left").pack(fill="x", padx=12, pady=10)
        ttk.Label(self.window, text=(
            "Штатная операция: ExitCharge (KUKA.AMR Suite 2.4, стр. 160). "
            "Перед испытанием нужны актуальная карта с зарядной точкой и согласованный "
            "локальный оператор. Интерфейс ExitCharge для этой версии контроллера "
            "не подтверждён; приложение только наблюдает и не отправляет команду."),
            wraplength=500, justify="left").pack(fill="x", padx=12, pady=(0, 8))
        frame = ttk.Frame(self.window)
        frame.pack(fill="both", expand=True, padx=12, pady=(0, 8))
        self.output = tk.Text(frame, wrap="none", state="disabled", font=("Consolas", 10))
        scrollbar = ttk.Scrollbar(frame, command=self.output.yview)
        self.output.configure(yscrollcommand=scrollbar.set)
        scrollbar.pack(side="right", fill="y")
        self.output.pack(side="left", fill="both", expand=True)
        ttk.Button(self.window, text="Закрыть", command=self.close).pack(pady=(0, 10))
        self.pending = None
        self.last = None
        self.refresh()

    def refresh(self):
        connected = self.app.connected_reader() is not None
        state, detail = snapshot(self.app.ros_messages, time.monotonic(), connected)
        self.state.set(state)
        if detail != self.last:
            y = self.output.yview()[0]
            self.output.configure(state="normal")
            self.output.delete("1.0", "end")
            self.output.insert("1.0", detail)
            self.output.configure(state="disabled")
            self.output.yview_moveto(y)
            self.last = detail
        self.pending = self.window.after(250, self.refresh)

    def close(self):
        if self.pending is not None:
            self.window.after_cancel(self.pending)
        self.window.destroy()
