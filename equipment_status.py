"""Read-only, per-device equipment reports. Not a safety assessment."""
import math

PARTS = {
    "laser_front": "Передний лидар",
    "laser_rear": "Задний лидар",
    "camera_3d_front": "Передняя 3D-камера",
    "camera_3d_rear": "Задняя 3D-камера",
    "camera_vision_up": "Верхняя камера машинного зрения",
    "camera_vision_down": "Нижняя камера машинного зрения",
}
PART_TOPICS = ("KeyPartStatus", "keypart")
LIMIT = 20  # UI freshness heuristic, not a KUKA timeout.
LASER_ERRORS = {
    2: "Нет данных, устройство отвечает на ping",
    3: "Нет данных, устройство не отвечает на ping",
    4: "Нарушена публикация данных",
    5: "Слишком много недействительных точек",
}
LABELS = {"ok": "Норма по сообщению", "fault": "Отклонение",
          "unknown": "Неопределённый статус", "stale": "Данные устарели",
          "missing": "Нет данных", "conflict": "Противоречие источников"}


def fresh(received, now, limit=LIMIT):
    return 0 <= now - received <= limit


def part_state(data):
    code = data.get("status")
    if type(code) is not int or not 0 <= code <= 255:
        return "unknown"
    return "ok" if code == 1 else "fault"


def camera_state(data):
    normal = data.get("is_normal")
    return "ok" if normal is True else "fault" if normal is False else "unknown"


def detail_text(value):
    if not isinstance(value, str):
        return ""
    return "Лидар в норме" if value.strip().lower() == "laser ok" else value.strip()[:500]


class EquipmentMonitor:
    def __init__(self):
        self.reset()

    def reset(self):
        self.records = {}

    def observe(self, topic, data, at):
        if topic not in (*PART_TOPICS, "camera") or not isinstance(data, dict):
            return
        if type(at) not in (int, float) or not math.isfinite(at):
            return
        field = "camera_sn" if topic == "camera" else "part_name"
        identity = data.get(field)
        if not isinstance(identity, str) or not identity.strip() or len(identity) > 160:
            return
        key = topic, identity.strip()
        previous = self.records.get(key)
        if previous is not None and previous[1] > at:
            return
        if previous is None and sum(t == topic for t, _ in self.records) >= 64:
            return
        self.records[key] = (dict(data), at)

    def rows(self, now):
        parts = list(PARTS) + sorted({p for t, p in self.records if t in PART_TOPICS} - PARTS.keys())
        rows = []
        for part in parts:
            reports = [(t, *self.records[t, part]) for t in PART_TOPICS if (t, part) in self.records]
            states = {part_state(d) for t, d, at in reports if fresh(at, now)}
            if len(states) > 1:
                state = "conflict"
            elif states:
                state = next(iter(states))
            else:
                state = "stale" if reports else "missing"
            details = []
            for t, d, at in reports:
                code = d.get("status")
                extra = LASER_ERRORS.get(code, "") if part.startswith("laser_") and type(code) is int else ""
                detail = detail_text(d.get("detail"))
                age = f"{max(0, now-at):.0f} с"
                line = f"ROS /{t} · код {code} · {age}"
                if not fresh(at, now): line += " · устарело"
                if extra: line += " · " + extra
                if detail: line += " · " + detail
                details.append(line)
            rows.append((PARTS.get(part, part), state, "\n".join(details) or "Сообщений нет; наличие устройства не подтверждено"))
        for t, sn in sorted(self.records):
            if t != "camera":
                continue
            data, at = self.records[t, sn]
            state = camera_state(data) if fresh(at, now) else "stale"
            desc = f"ROS /camera · is_normal={data.get('is_normal')} · {max(0, now-at):.0f} с"
            detail = detail_text(data.get("state_detail"))
            rows.append(("Камера SN " + sn, state, desc + (" · " + detail if detail else "")))
        return rows

    def report(self, now, ros):
        lines = ["Состояние датчиков по сообщениям KUKA",
                 "Актуальность отчёта: до 20 с (порог интерфейса). Отсутствие сообщения не означает поломку.", ""]
        for name, state, detail in self.rows(now):
            lines.extend([f"{name} — {LABELS[state]}", detail, ""])
        if not any(t == "camera" for t, _ in self.records):
            lines.extend(["ROS /camera — сообщения не получены (канал событий камеры)", ""])
        lines.extend(["Контроллер и элементы безопасности — только сообщённые значения"])
        record = ros.get("status")
        if record is None:
            lines.append("ROS /status: нет данных")
        else:
            data, at = record
            if not fresh(at, now, 5):
                lines.append(f"ROS /status: данные устарели ({max(0, now-at):.0f} с)")
            else:
                lines.append(f"ROS /status: {max(0, now-at):.1f} с назад")
                for name, field in (("Двигатели включены", "motor_enabled"),
                                    ("Аварийный останов активен", "emergency_on"),
                                    ("Готовность к движению", "amr_readytomove"),
                                    ("Локализация в норме", "localizer_normal")):
                    val = data.get(field)
                    lines.append(f"{name}: " + ("да" if val is True else "нет" if val is False else "нет данных"))
                edge = data.get("touch_edge_on")
                if type(edge) is int and 0 <= edge <= 255:
                    lines.append(f"Передний бампер: {'сработал' if edge & 1 else 'не сработал'}")
                    lines.append(f"Задний бампер: {'сработал' if edge & 2 else 'не сработал'} · маска {edge}")
                else:
                    lines.append("Бамперы: нет данных")
                lines.append("Safety PLC (сырой код): " + str(data.get("safety_plc_state", "нет данных")))
        lines.append("\nНе является подтверждением безопасности или разрешением на движение.")
        return "\n".join(lines)
