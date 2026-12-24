"""Modal, read-only native RobotControlManager diagnostic window."""
import tkinter as tk
from tkinter import ttk, filedialog, messagebox

from nng_mapping import write_capture
from rcm_state import RCMReader, MAP_STATES, MAP_TYPES, POSE_QUALITY, NAV_MODES, TASK_STATES


def enum(code, labels):
    return f"{labels[code]} ({code})" if 0 <= code < len(labels) else f"Неизвестно ({code})"


def report_text(report):
    if report is None:
        return "Нет свежего декодированного RobotState. Сохраните кадры для диагностики формата."
    lines = ["Состояние картографии (RobotControlManager)"]
    m = report["mapping"]
    if m is None:
        lines.append("MapStatus отсутствует")
    elif m.get("wire_empty"):
        lines.append("MapStatus пустой: нет явно переданных полей")
    else:
        lines += [f"Карта: {m['map_name'] or '—'}", f"Состояние: {enum(m['status'], MAP_STATES)}",
                  f"Тип: {enum(m['type'], MAP_TYPES)}", f"Прогресс (исходное число): {m['progress_raw']}",
                  f"Текстурный планировщик: {enum(m['planner_texture_mapping_status'], MAP_STATES)}",
                  f"Описание ошибки: {m['error_info'] or '—'}"]
    lines += ["", "Локализация"]
    loc = report["localizer"]
    if loc is None:
        lines.append("LocalizerStatus отсутствует")
    else:
        lines += [f"Качество по сообщению: {enum(loc['pose_quality'], POSE_QUALITY)}",
                  f"Совпадение с картой (исходное число): {loc['match_rate']}",
                  f"Источник позы (код): {loc['pose_source']}",
                  f"Поза (координаты RCM, привязка не проверена): {loc['pose']}",
                  f"Точек локализации: {loc['pointcloud_count']}",
                  f"Описание ошибки: {loc['error_info'] or '—'}"]
    lines += ["", "Приложение и задача", f"Режим навигации: {enum(report['nav_mode'], NAV_MODES)}",
              f"Статус приложения (код): {report['app_status']}",
              f"Платформа (код): {report['schedule_platform']}"]
    t = report["task"]
    if t is not None:
        lines += [f"Задача: {t['task_id']} · тип {t['task_type']}",
                  f"Статус: {enum(t['status'], TASK_STATES)}", f"Ошибка задачи: {t['error_info'] or '—'}"]
    else:
        lines.append("TaskStatus отсутствует")
    lines += [f"Передний / задний лидар: {report['front_lidar_count']} / {report['rear_lidar_count']} точек",
              f"Время сообщения (сырое): {report['timestamp']}", "",
              "Ошибки приложения:", *(report["app_errors"] or ("—",)),
              "", "Ошибки маршрутизации:", *(report["routing_errors"] or ("—",))]
    return "\n".join(lines)


class RCMStateDialog:
    def __init__(self, parent, host):
        self.reader = RCMReader(host)
        self.window = tk.Toplevel(parent)
        self.window.title("KUKA | RobotControlManager — телеметрия")
        self.window.geometry("860x690")
        self.window.minsize(580, 420)
        self.window.transient(parent)
        self.window.protocol("WM_DELETE_WINDOW", self.close)
        self.window.bind("<Destroy>", self.destroyed, add="+")
        self.timer = None
        self.last_text = None
        self.status = tk.StringVar(self.window)
        ttk.Label(self.window, text="Штатное состояние KUKA", font=("Segoe UI", 16, "bold")).pack(anchor="w", padx=12, pady=(12, 3))
        ttk.Label(self.window, text=self.reader.address + " · SUB · только чтение").pack(anchor="w", padx=12)
        ttk.Label(self.window, textvariable=self.status, wraplength=800).pack(fill="x", padx=12, pady=5)
        bar = ttk.Frame(self.window)
        bar.pack(fill="x", padx=12)
        self.save_button = ttk.Button(bar, text="Сохранить кадры ZIP…", command=self.save, state="disabled")
        self.save_button.pack(side="left")
        ttk.Button(bar, text="Закрыть", command=self.close).pack(side="right")
        body = ttk.Frame(self.window)
        body.pack(fill="both", expand=True, padx=12, pady=8)
        self.text = tk.Text(body, wrap="word", state="disabled")
        scroll = ttk.Scrollbar(body, command=self.text.yview)
        self.text.configure(yscrollcommand=scroll.set)
        scroll.pack(side="right", fill="y")
        self.text.pack(fill="both", expand=True)
        ttk.Label(self.window, text="Данные RCM не подтверждают безопасность и не разрешают движение. "
                  "Отсутствующие сообщения не считаются нормой. Формат проверен статически.",
                  wraplength=800).pack(fill="x", padx=12, pady=(0, 12))
        self.window.grab_set()
        self.reader.start()
        self.refresh()

    def refresh(self):
        snap = self.reader.snapshot()
        age = snap["report_age"]
        self.status.set(f"{snap['state']} · кадров {snap['frames']} · декодировано {snap['decoded']} · "
                        + ("нет RobotState" if age is None else f"последний RobotState {age:.1f} с назад"))
        rendered = report_text(snap["report"])
        if snap["report"] is None and snap["prefix"]:
            rendered += "\n\nПоследний кадр (начало HEX): " + snap["prefix"]
        if rendered != self.last_text:
            y = self.text.yview()[0]
            self.text.configure(state="normal")
            self.text.delete("1.0", "end")
            self.text.insert("1.0", rendered)
            self.text.configure(state="disabled")
            self.text.yview_moveto(y)
            self.last_text = rendered
        self.save_button.configure(state="normal" if snap["frames"] else "disabled")
        self.timer = self.window.after(400, self.refresh)

    def save(self):
        samples = self.reader.samples()
        if not samples:
            return
        path = filedialog.asksaveasfilename(parent=self.window, defaultextension=".zip",
                                           initialfile="kuka_rcm_state.zip", filetypes=[("ZIP", "*.zip")])
        if path:
            try:
                write_capture(path, self.reader.address, samples)
            except (OSError, ValueError) as exc:
                messagebox.showerror("RCM", str(exc), parent=self.window)

    def destroyed(self, event):
        if event.widget is self.window:
            self.reader.close()
            if self.timer is not None:
                self.window.after_cancel(self.timer)
                self.timer = None

    def close(self):
        self.reader.close()
        if self.timer is not None:
            self.window.after_cancel(self.timer)
            self.timer = None
        self.window.destroy()
