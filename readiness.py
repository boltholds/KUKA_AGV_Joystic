"""Desktop observations of bench preflight and mapping state, never a motion permit."""
from dataclasses import dataclass
import math

# Mirror bench_pulse.permit telemetry constraints. The actual worker remains unchanged.
STATUS_FIELDS = (
    ("mode", 2, "Ручной режим"),
    ("motor_enabled", True, "Двигатели включены"),
    ("amr_ready", True, "Готовность платформы"),
    ("amr_readytomove", True, "Готовность к движению"),
    ("amr_pause", False, "Пауза"),
    ("sleeping", False, "Спящий режим"),
    ("amr_lowpower", False, "Низкий заряд по контроллеру"),
    ("amr_offlinestate", False, "Автономное отключение"),
    ("emergency_on", False, "Аварийный останов"),
    ("obstaclestate_on", False, "Препятствие по контроллеру"),
    ("touch_edge_on", 0, "Контактный датчик"),
    ("error_type", 0, "Тип ошибки контроллера"),
    ("error_code", 0, "Код ошибки контроллера"),
    ("cs_isconnection", 0, "Подключение зарядной станции"),
)
BATTERY_FIELDS = (("charge_status", 0, "Состояние зарядки"),
                  ("charge_station_status", 0, "Состояние зарядной станции"),
                  ("error_code", 0, "Ошибка батареи"))
WHEELS = (("left_speed", "Левое колесо"), ("right_speed", "Правое колесо"),
          ("left_cmd_speed", "Команда левого колеса"), ("right_cmd_speed", "Команда правого колеса"))


@dataclass(frozen=True)
class Check:
    field: str
    label: str
    state: str
    actual: object
    expected: object


def number(value):
    if type(value) not in (float, int):
        return False
    try:
        return math.isfinite(value)
    except OverflowError:
        return False


def recent(record, now, limit):
    if not isinstance(record, (tuple, list)) or len(record) != 2:
        return None
    data, at = record
    if not isinstance(data, dict) or not number(at) or not 0 <= now-at <= limit:
        return None
    return data


def age(record, now):
    if isinstance(record, (tuple, list)) and len(record) == 2 and number(record[1]) and record[1] <= now:
        return now-record[1]
    return None


def checks(ros, now):
    """Report each telemetry check independently; never substitutes for live permit()."""
    out = []
    for topic, limit, fields in (("status", .5, STATUS_FIELDS), ("battery", 8., BATTERY_FIELDS)):
        record = ros.get(topic)
        data = recent(record, now, limit)
        a = age(record, now)
        out.append(Check(topic + ".age", "Свежесть /" + topic, "ok" if data is not None else "unknown",
                         a, f"≤ {limit:g} с"))
        for field, expected, label in fields:
            v = None if data is None else data.get(field)
            valid = type(v) is type(expected)
            state = "unknown" if not valid else "ok" if v == expected else "blocked"
            out.append(Check(topic+"."+field,label,state,v,expected))
        ranges = (("voltage","Напряжение",48,50),("percentage","Заряд, %",30,100)) if topic == "battery" else ()
        ranges += tuple((f,label,-.001,.001) for f,label in WHEELS) if topic == "status" else ()
        for field,label,lo,hi in ranges:
            v = None if data is None else data.get(field)
            state = "unknown" if not number(v) else "ok" if lo <= v <= hi else "blocked"
            out.append(Check(topic+"."+field,label,state,v,f"{lo:g}…{hi:g}"))
        if topic == "status":
            v = None if data is None else data.get("motion_state")
            out.append(Check("status.motion_state","Состояние движения",
                             "unknown" if type(v) is not int else "ok" if v == 0 else "blocked",v,0))
    return tuple(out)


def commissioning_context(ros, now):
    """Report separate source fields. Never infer a motion permission or a pose."""
    sources = (
        ("status", .5, ("mode", "error_type", "error_code", "raw_error_code",
                          "localizer_normal", "cs_isconnection", "safety_plc_state")),
        ("app_running_status", 10., ("master_mode", "navigation_mode", "sub_nav_mode",
                                      "current_map", "device_status", "error_level", "amr_task_state")),
        ("localizer_pose", 5., ("map_id", "kuka_localizer_pose_quality", "fps")),
        ("localizer_pose_ext", 5., ("map_match_rate", "pose_confidence", "pose_source")),
        ("planningStatus", 5., ("task_status", "safe_status", "error_type",
                                  "error_code", "remote_control_status")),
    )
    out = {}
    for topic, limit, fields in sources:
        record = ros.get(topic)
        data = recent(record, now, limit)
        out[topic] = {
            "age_s": age(record, now),
            "fresh": data is not None,
            "fields": {field: data.get(field) if data is not None else None
                       for field in fields},
        }
    return out


MAP_MAX_AGE = 8.0


def mapping_comparison(ros_record, rcm_snapshot, now):
    """Only compare active/non-active semantics observed on this firmware.
    Return no verdict on stale, missing or unknown states. Not map registration.
    """
    ros = recent(ros_record, now, MAP_MAX_AGE)
    if ros is None:
        return "unknown", "Нет свежего ответа MappingModuleStatus"
    raw = ros.get("module_status")
    if type(raw) is not int or raw not in (0,1,2,3,4):
        return "unknown", "Неизвестный ROS module_status"
    if ros.get("error_info") or raw == 3:
        return "error", "MapperMain сообщает ошибку"
    if raw == 4:
        return "unknown", "MapperMain оптимизирует; прямое соответствие RCM не проверено"
    report = rcm_snapshot.get("report")
    rcm_age = rcm_snapshot.get("report_age")
    if not isinstance(report, dict) or not number(rcm_age) or not 0 <= rcm_age <= 3:
        return "unknown", "Нет свежего RobotState"
    if abs(age(ros_record, now) - rcm_age) > 5:
        return "unknown", "Слишком большой разрыв времени приёма; обновите ROS"
    m = report.get("mapping")
    if not isinstance(m,dict) or m.get("wire_empty") is True:
        if raw == 1:
            return "mismatch", "MapperMain активен; RCM не передал непустой MapStatus"
        return "unknown", "RCM не передал непустой MapStatus"
    code=m.get("status")
    if type(code) is not int or code not in range(5):
        return "unknown", "Неизвестный RCM MapStatus"
    if m.get("error_info") or code == 3:
        return "error", "RCM сообщает ошибку картографии"
    if (raw == 1 and code == 1) or (raw == 0 and code == 0) or (raw == 2 and code == 2):
        return "consistent", "Наблюдаемые состояния согласуются; ID и карта не подтверждены"
    if code == 4:
        return "unknown", "RCM сообщает оптимизацию; прямое соответствие ROS не проверено"
    return "mismatch", "Наблюдаемые состояния различаются; причина не установлена"
