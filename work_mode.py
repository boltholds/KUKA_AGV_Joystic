"""Reported operating mode only; not a safety signal or a command interface."""
from datetime import datetime
import math

LABELS = {
    "MANUAL": "Ручной режим",
    "AUTOMATIC": "Автоматический режим",
    "SEMIAUTOMATIC": "Полуавтоматический режим",
    "SERVICE": "Сервисный режим",
    "TEACHIN": "Режим обучения",
    "UNKNOWN": "Режим неизвестен",
    "CONFLICT": "Режимы не совпадают",
}


def recent(received, now, limit):
    return (type(received) in (int, float) and math.isfinite(received)
            and 0 <= now-received <= limit)


def reported_mode(ros, mqtt, serial, now, wall_now):
    # The supplied AppRunningStatus IDL defines 0xE as manual. All other
    # device_status values are task states, not proof of automatic mode.
    record = ros.get("app_running_status")
    manual = False
    if record:
        data, received = record
        manual = (isinstance(data, dict) and recent(received, now, 5)
                  and str(data.get("device_number")) == serial
                  and type(data.get("device_status")) is int
                  and data["device_status"] == 0xE)
    record = mqtt.get("state")
    connection = mqtt.get("connection")
    # An explicit offline/broken report supersedes an earlier state sample,
    # including retained last-will/connection messages.
    offline = bool(connection and isinstance(connection[0], dict)
                   and str(connection[0].get("serialNumber")) == serial
                   and connection[0].get("connectionState") in ("OFFLINE", "CONNECTIONBROKEN"))
    vda = None
    if record and not offline:
        data, retained, received = record
        if (isinstance(data, dict) and retained is False and recent(received, now, 75)
                and str(data.get("serialNumber")) == serial
                and data.get("manufacturer") == "kuka"):
            try:
                stamp = datetime.fromisoformat(data["timestamp"].replace("Z", "+00:00"))
                age = (wall_now-stamp).total_seconds()
                mode = data.get("operatingMode")
                if -10 <= age <= 75 and isinstance(mode, str) and mode in (
                        "MANUAL", "AUTOMATIC", "SEMIAUTOMATIC", "SERVICE", "TEACHIN"):
                    vda = mode
            except (KeyError, AttributeError, TypeError, ValueError, OverflowError):
                pass
    if manual and vda and vda != "MANUAL":
        return "CONFLICT", "ROS: MANUAL / VDA: " + vda
    if manual:
        return "MANUAL", "ROS 2 · AppRunningStatus" + (" + VDA" if vda else "")
    if vda:
        return vda, "VDA 5050 · state"
    return "UNKNOWN", "Нет свежего подтверждения режима"
