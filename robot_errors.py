"""Read-only, Russian diagnostic presentation; not a safety assessment."""
from collections import deque
from dataclasses import dataclass
from datetime import datetime, timezone
import math
import tkinter as tk
from tkinter import ttk

# Labels and levels confirmed in the robot's English screen/i18n XML.
KUKA_ERRORS = {
    # KUKA.AMR Suite 2.4 V2, section 11.1.2, pages 170–171.
    0x0202: ("Fatal Error", "Сработал передний бампер (Fatal Error)"),
    0x0203: ("Fatal Error", "Сработал задний бампер (Fatal Error)"),
    0x0204: ("Fatal Error", "Аварийный останов (Fatal Error)"),
    0x0307: ("Fatal Error", "Критически низкий заряд батареи (Fatal Error)"),
    0x0B07: ("Error", "Контроллер получил команду Stop"),
    0x8201: (1, "Недостоверная локализация SLAM (Current pose not credible)"),
    0x860C: (2, "Ошибка оборудования SSD PCIe"),
    0x860D: (2, "Ошибка оборудования Wi-Fi PCIe"),
    0x860E: (2, "Ошибка оборудования нижней камеры"),
    0x860F: (2, "Ошибка оборудования верхней камеры"),
    0x8610: (2, "Аппаратная ошибка камеры Visual SLAM (VSLAM)"),
    0x8670: (0, "Чрезмерная загрузка процессора"),
    0x8671: (0, "Перегрев процессора"),
    0x8672: (0, "Чрезмерное использование оперативной памяти"),
    0x8673: (2, "Недостаточно места в памяти устройства"),
    0x8674: (0, "Ошибка синхронизации времени NTP"),
}
BASE_FLAGS = {
    "config_fault": "Ошибка конфигурации базового контроллера",
    "odom_timeout": "Тайм-аут одометрии",
    "controller_status_timeout": "Тайм-аут состояния контроллера",
    "timesync_fault": "Ошибка синхронизации времени контроллера",
    "controller_offline": "Контроллер не на связи",
}
VDA_LEVELS = {"WARNING": "Предупреждение", "FATAL": "Критический (FATAL)"}

# Diagnostic policy only. Never used as a motion permit or an error mask.
SLAM_POSE_ERROR = 0x8201
SLAM_POSE_POLICY = ("Офлайн-планирование и просмотр сканов доступны. "
                    "Реальное движение: требования preflight не изменены; "
                    "штатный режим первичной картографии не подтверждён.")


@dataclass(frozen=True)
class Diagnostic:
    source: str
    code: str
    level: str
    description: str


def valid_code(value):
    return type(value) is int and 0 <= value <= 0xFFFFFFFF


def code_text(value):
    return f"0x{value:04X} ({value})" if valid_code(value) else "нет данных"


def kuka_code(source, value):
    if not valid_code(value) or value == 0:
        return None
    level, description = KUKA_ERRORS.get(value, (None, "Неизвестный код: требуется словарь KUKA"))
    if value == SLAM_POSE_ERROR:
        description += ". " + SLAM_POSE_POLICY
    return Diagnostic(source, code_text(value), str(level) if level is not None else "неизвестен", description)


def status_rows(data):
    rows = []
    for field in ("raw_error_code", "error_code"):
        row = kuka_code("ROS /status · " + field, data.get(field))
        if row:
            rows.append(row)
    value = data.get("error_type")
    if valid_code(value) and value:
        rows.append(Diagnostic("ROS /status · error_type", code_text(value), "не расшифрован",
                               "Тип ошибки контроллера; значение сохраняется без интерпретации"))
    if data.get("localizer_normal") is False:
        rows.append(Diagnostic("ROS /status · localizer_normal", "false", "состояние",
                               "Локализация не в норме"))
    return rows


def base_rows(data):
    rows = []
    value = data.get("error_code")
    if valid_code(value) and value:
        rows.append(Diagnostic("ROS /base_control_status", code_text(value),
                               str(data.get("error_type", "неизвестен")), "Маска ошибок базового контроллера"))
    for field, description in BASE_FLAGS.items():
        if data.get(field) is True:
            rows.append(Diagnostic("ROS /base_control_status", field, "состояние", description))
    return rows


def app_rows(data):
    values = data.get("error_code")
    if not isinstance(values, (list, tuple)):
        return []
    return [row for value in dict.fromkeys(v for v in values if valid_code(v))
            if (row := kuka_code("ROS /app_running_status", value))]


def vda_rows(data):
    values = data.get("errors")
    if not isinstance(values, list):
        return []
    rows = []
    for item in values[:200]:
        if not isinstance(item, dict):
            continue
        kind = str(item.get("errorType", "неизвестен"))[:200]
        level = str(item.get("errorLevel", "неизвестен"))[:80]
        description = str(item.get("errorDescription") or "")[:500]
        rows.append(Diagnostic("VDA 5050 /state", kind, VDA_LEVELS.get(level, level),
                               "Сообщение VDA 5050" + (": " + description if description else " (описание отсутствует)")))
    return rows


def source_age(received, now, limit):
    if type(received) not in (int, float) or not math.isfinite(received) or received > now:
        return "актуальность не подтверждена", False
    age = now - received
    return (("данные устарели" if age > limit else "получено") + f" {age:.1f} с назад", age <= limit)


def vda_age(data, retained, received, now, wall_now):
    label, fresh = source_age(received, now, 75)
    if retained:
        return label + " · сохранённое MQTT-сообщение", False
    try:
        stamp = datetime.fromisoformat(data["timestamp"].replace("Z", "+00:00"))
        age = (wall_now - stamp).total_seconds()
        if not -10 <= age <= 75:
            return label + " · время источника неактуально", False
    except (KeyError, AttributeError, ValueError, TypeError, OverflowError):
        return label + " · время источника не проверено", False
    return label, fresh


def diagnostic_report(ros, mqtt, now, wall_now):
    result = []
    for topic, limit, build in (("status", 2, status_rows), ("base_control_status", 5, base_rows),
                                ("app_running_status", 10, app_rows)):
        record = ros.get(topic)
        if record is None:
            result.append((f"ROS /{topic}: нет данных", []))
            continue
        data, received = record
        label, fresh = source_age(received, now, limit)
        entries = build(data)
        if fresh and not entries:
            label += " · ненулевые известные поля ошибок не обнаружены"
        if topic == "status":
            label += " · raw_error_code: " + code_text(data.get("raw_error_code"))
            label += " · error_code: " + code_text(data.get("error_code"))
        result.append((f"ROS /{topic}: {label}", entries))
    record = mqtt.get("state")
    if record is None:
        result.append(("VDA 5050 /state: нет данных", []))
    else:
        data, retained, received = record
        label, _ = vda_age(data, retained, received, now, wall_now)
        result.append(("VDA 5050 /state: " + label, vda_rows(data)))
    return result


def reset_guidance(snapshot):
    """Manufacturer procedures, not an authorization or command dispatcher."""
    if snapshot is None:
        return "Нет свежего исходного статуса. Процедура не определена."
    raw, processed, error_type = snapshot[1:4]
    if not all(valid_code(v) for v in (raw, processed, error_type)):
        return "Неполный статус контроллера. Процедура не определена."
    codes = {raw, processed} - {0}
    if codes & {0x0202, 0x0203, 0x0204, 0x0307}:
        return ("Обнаружена критическая ошибка, требующая штатного аппаратного Reset "
                "(KUKA.AMR Suite 2.4 V2, §11.1.2, стр. 170). "
                "Если штатная процедура уже выполнена и ошибка сохраняется, "
                "передайте отчёт специалисту по обслуживанию. "
                "Программная команда из этого окна не отправляется.")
    if codes == {0x0B07}:
        return ("Для 0x0B07 руководство указывает Clear Errors в KUKA.AMR Suite "
                "в DebugMode (§11.1.2, стр. 171). Выполняйте только по штатной процедуре "
                "после проверки остальных ошибок. Это окно наблюдает результат.")
    if codes or error_type:
        return ("Для текущего сочетания кодов программное квитирование не подтверждено. "
                "См. руководство KUKA и штатные средства диагностики.")
    return "На исходной выборке контроллера ненулевые коды не зарегистрированы."


class ResetObservation:
    """Observe reported status during a physical reset attempt; never send commands."""
    FIELDS = ("rst_on", "raw_error_code", "error_code", "error_type",
              "touch_edge_on", "localizer_normal")
    DURATION = 30.0

    def __init__(self):
        self.started = None
        self.baseline = None
        self.last = None
        self.last_received = None
        self.events = deque(maxlen=100)
        self.samples = 0
        self.reset_seen = False
        self.zero_since = None

    def start(self, record, now):
        self.__init__()
        self.started = now
        if record is not None:
            data, received = record
            if source_age(received, now, 2)[1]:
                self.baseline = self.snapshot(data)

    @classmethod
    def snapshot(cls, data):
        return tuple(data.get(field) for field in cls.FIELDS)

    def observe(self, data, received):
        if self.started is None or not self.started < received <= self.started + self.DURATION:
            return
        if self.last_received is not None and received <= self.last_received:
            return
        state = self.snapshot(data)
        self.samples += 1
        previous_received = self.last_received
        self.last_received = received
        codes = state[1:4]
        if all(type(code) is int and code == 0 for code in codes):
            if (self.zero_since is None or previous_received is None
                    or received - previous_received > 2):
                self.zero_since = received
        else:
            self.zero_since = None
        if data.get("rst_on") is True:
            self.reset_seen = True
        if state != self.last:
            self.events.append((received, state))
        self.last = state

    @classmethod
    def format_state(cls, snapshot):
        if snapshot is None:
            return "нет свежих данных"
        parts = []
        for field, value in zip(cls.FIELDS, snapshot):
            if field in ("raw_error_code", "error_code", "error_type"):
                value = code_text(value)
            elif value is None:
                value = "нет данных"
            parts.append(f"{field}: {value}")
        return " · ".join(parts)

    def outcome(self, now):
        if self.started is None:
            return "Наблюдение не начато."
        if self.baseline is None or not all(valid_code(v) for v in self.baseline[1:4]):
            return "Нет полного исходного статуса; результат сброса неизвестен."
        # After the recording ends, assess freshness at the end of the window,
        # not at the later time when the operator reads/copies the report.
        sampled_until = min(now, self.started + self.DURATION)
        if self.last_received is None or not source_age(self.last_received, sampled_until, 2)[1]:
            return "Нет свежей итоговой выборки; результат сброса неизвестен."
        if not all(valid_code(v) for v in self.last[1:4]):
            return "Итоговый статус неполный; результат сброса неизвестен."
        if any(self.last[1:4]):
            return "Ненулевые поля ошибок контроллера сохраняются."
        if not any(self.baseline[1:4]):
            return "Исходных ненулевых кодов не было; сброс не подтверждён."
        if self.zero_since is None or self.last_received - self.zero_since < 3:
            return "Поля ошибок равны нулю; ожидается устойчивое наблюдение (3 с)."
        return ("В наблюдаемом потоке три поля ошибок контроллера равны нулю "
                "не менее 3 с. Это не подтверждает устранение неисправности.")

    def report(self, now):
        if self.started is None:
            return ("Нажмите «Сброс ошибок — наблюдение», чтобы записать телеметрию "
                    "до и после штатного сброса. Команда роботу не отправляется.")
        elapsed = max(0, now - self.started)
        result = ["Наблюдение " + (f"активно; осталось {max(0, self.DURATION-elapsed):.0f} с"
                  if elapsed < self.DURATION else "завершено"),
                  f"Новых сообщений /status: {self.samples}",
                  "rst_on=true: " + ("наблюдался" if self.reset_seen else
                                      "не наблюдался (короткий импульс мог быть пропущен)"),
                  "", "Процедура: " + reset_guidance(self.baseline),
                  "", "Результат: " + self.outcome(now),
                  "", "До начала: " + self.format_state(self.baseline),
                  "Последняя выборка: " + self.format_state(self.last)]
        if self.last_received is None:
            result.append("Нет новых данных; результат сброса неизвестен.")
        else:
            result.append("Актуальность последней выборки: " + source_age(self.last_received, now, 2)[0])
        result.extend(["", "Изменения состояния:"])
        for received, snapshot in self.events:
            result.append(f"+{received-self.started:.2f} с  " + self.format_state(snapshot))
        result.extend(["", "Только наблюдение. Даже нулевые коды не подтверждают "
                       "устранение аппаратной неисправности или разрешение движения."])
        return "\n".join(result)


class ErrorHistory:
    """Bounded history of changes in observed raw/processed ROS error codes."""
    def __init__(self):
        self.entries = deque(maxlen=200)
        self.previous = {}
        self.reset_observation = ResetObservation()

    def reset(self):
        self.entries.clear()
        self.previous.clear()
        self.reset_observation = ResetObservation()

    def observe(self, data, now):
        self.reset_observation.observe(data, now)
        for field in ("raw_error_code", "error_code", "error_type"):
            value = data.get(field)
            if not valid_code(value):
                continue
            if value != self.previous.get(field):
                self.previous[field] = value
                if value:
                    row = (Diagnostic("ROS /status · error_type", code_text(value),
                                      "не расшифрован", "Тип ошибки контроллера")
                           if field == "error_type" else kuka_code("ROS /status · " + field, value))
                    self.entries.append((now, row))
                # Zero is not evidence that an earlier fault is resolved.


class RobotErrorsDialog:
    def __init__(self, app):
        self.app = app
        self.window = tk.Toplevel(app.root)
        self.window.title("KUKA | Ошибки робота")
        self.window.geometry("900x550")
        self.window.minsize(630, 400)
        body = ttk.Frame(self.window, padding=12)
        body.pack(fill="both", expand=True)
        ttk.Label(body, text="Ошибки и диагностика робота", font=("Segoe UI", 15, "bold")).pack(anchor="w")
        ttk.Label(body, text="Только телеметрия. Уровни KUKA показаны как в словаре; окно не подтверждает безопасность.",
                  wraplength=800).pack(anchor="w", pady=(4, 10))
        tabs = ttk.Notebook(body)
        tabs.pack(fill="both", expand=True)
        self.tabs = tabs
        self.current = self._text_tab(tabs, "Текущие сообщения")
        self.history = self._text_tab(tabs, "Наблюдавшиеся коды ROS")
        self.equipment = self._text_tab(tabs, "Состояние оборудования")
        self.reset_view = self._text_tab(tabs, "Наблюдение Reset")
        self._add_reset_simulation(tabs)
        bar = ttk.Frame(body)
        bar.pack(fill="x", pady=(8, 0))
        ttk.Button(bar, text="Копировать отчёт", command=self.copy).pack(side="left")
        ttk.Button(bar, text="Сброс ошибок — наблюдение", command=self.observe_reset).pack(side="left", padx=8)
        ttk.Button(bar, text="Закрыть", command=self.window.destroy).pack(side="right")
        self.last = {}

    def _add_reset_simulation(self, tabs):
        from reset_simulator import SCENARIOS, simulate
        frame = ttk.Frame(tabs, padding=12)
        tabs.add(frame, text="Модель сброса")
        ttk.Label(frame, text="Офлайн-имитатор. Только синтетические данные, "
                  "без отправки ClearErrorMessage на робота.",
                  wraplength=550).pack(anchor="w", pady=(0, 8))
        selector = ttk.Combobox(frame, state="readonly",
                                values=[scenario.title for scenario in SCENARIOS])
        selector.pack(fill="x")
        selector.current(0)
        output = tk.Text(frame, wrap="word", height=12, state="disabled",
                         font=("Segoe UI", 10))
        def run():
            result = simulate(SCENARIOS[selector.current()])
            output.configure(state="normal")
            output.delete("1.0", "end")
            output.insert("1.0", result.report())
            output.configure(state="disabled")
        ttk.Button(frame, text="Выполнить тест сброса", command=run).pack(anchor="w", pady=8)
        output.pack(fill="both", expand=True)

    def observe_reset(self):
        import time
        now = time.monotonic()
        self.app.error_history.reset_observation.start(self.app.ros_messages.get("status"), now)
        self.tabs.select(3)
        self.update(now)

    def show_equipment(self):
        self.tabs.select(2)

    def _text_tab(self, tabs, label):
        frame = ttk.Frame(tabs)
        tabs.add(frame, text=label)
        scroll = ttk.Scrollbar(frame)
        scroll.pack(side="right", fill="y")
        view = tk.Text(frame, wrap="word", font=("Segoe UI", 10), padx=12, pady=10,
                       state="disabled", yscrollcommand=scroll.set)
        view.pack(fill="both", expand=True)
        scroll.config(command=view.yview)
        return view

    def _replace(self, view, text):
        if self.last.get(view) == text:
            return
        pos = view.yview()[0]
        view.configure(state="normal")
        view.delete("1.0", "end")
        view.insert("1.0", text)
        if view is self.equipment:
            colors = {"Норма по сообщению": "#187542", "Отклонение": "#ae2929",
                      "Противоречие источников": "#ae2929", "Данные устарели": "#906000",
                      "Нет данных": "#68717a", "Неопределённый статус": "#906000"}
            for i, line in enumerate(text.splitlines(), 1):
                state = line.rsplit(" — ", 1)[-1]
                if state in colors:
                    view.tag_configure(state, foreground=colors[state], font=("Segoe UI", 10, "bold"))
                    view.tag_add(state, f"{i}.0", f"{i}.end")
        view.configure(state="disabled")
        view.yview_moveto(pos)
        self.last[view] = text

    def update(self, now):
        self._replace(self.reset_view, self.app.error_history.reset_observation.report(now))
        self._replace(self.equipment, self.app.equipment_monitor.report(now, self.app.ros_messages))
        groups = diagnostic_report(self.app.ros_messages, self.app.messages, now, datetime.now(timezone.utc))
        lines = []
        for heading, rows in groups:
            lines.append(heading)
            for row in rows:
                lines.append(f"  {row.code} · уровень: {row.level}\n  {row.source}\n  {row.description}")
            lines.append("")
        self._replace(self.current, "\n".join(lines))
        history = [f"{max(0, now - t):.0f} с назад · {row.code} · {row.source}\n{row.description}\n"
                   for t, row in reversed(self.app.error_history.entries)]
        self._replace(self.history, "История наблюдений текущего ROS-подключения; не подтверждает устранение ошибок.\n\n"
                      + ("\n".join(history) if history else "Ненулевые коды пока не наблюдались."))

    def copy(self):
        self.window.clipboard_clear()
        self.window.clipboard_append(self.current.get("1.0", "end-1c") + "\n\n" + self.history.get("1.0", "end-1c") + "\n\n" + self.equipment.get("1.0", "end-1c") + "\n\n" + self.reset_view.get("1.0", "end-1c"))

