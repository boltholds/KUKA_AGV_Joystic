"""Operator-guided mode selection. No mode or movement commands are sent."""
import tkinter as tk
from tkinter import ttk
from work_mode import LABELS


class WorkModeDialog:
    def __init__(self, app):
        self.app = app
        self.window = tk.Toplevel(app.root)
        self.window.title("KUKA | Смена режима")
        self.window.transient(app.root)
        self.window.grab_set()
        self.window.resizable(False, False)
        body = ttk.Frame(self.window, padding=18)
        body.pack(fill="both", expand=True)
        self.actual = tk.StringVar()
        ttk.Label(body, textvariable=self.actual, font=("Segoe UI", 13, "bold")).pack(anchor="w")
        self.source = tk.StringVar()
        ttk.Label(body, textvariable=self.source).pack(anchor="w", pady=(2, 12))
        ttk.Label(body, text="Выберите желаемый режим:").pack(anchor="w")
        self.target = tk.StringVar(value="")
        for mode in ("MANUAL", "AUTOMATIC"):
            ttk.Radiobutton(body, text=LABELS[mode], value=mode, variable=self.target,
                            command=self.refresh).pack(anchor="w", pady=3)
        ttk.Label(body, text="Переключите режим штатным органом управления KUKA. "
                  "Удалённая команда смены режима пока не подтверждена.",
                  wraplength=420).pack(anchor="w", pady=10)
        ttk.Label(body, text="Перед автоматическим режимом: исключите активные/ожидающие "
                  "задания, проверьте карту и условия безопасного пуска. "
                  "Индикатор не подтверждает безопасность.",
                  wraplength=420).pack(anchor="w", pady=(0, 10))
        self.result = tk.StringVar()
        ttk.Label(body, textvariable=self.result, wraplength=420).pack(anchor="w")
        ttk.Button(body, text="Закрыть", command=self.window.destroy).pack(anchor="e", pady=(10, 0))
        self.refresh()

    def refresh(self):
        mode, source = self.app.current_work_mode()
        self.actual.set(LABELS[mode])
        self.source.set(source)
        target = self.target.get()
        if not target:
            result = "Выберите режим для наблюдения."
        elif target == mode:
            result = "Режим подтверждён телеметрией. Команда из программы не отправлялась."
        else:
            result = "Ожидаем подтверждение: " + LABELS[target]
        self.result.set(result)

    def update(self):
        if self.window.winfo_exists():
            self.refresh()
