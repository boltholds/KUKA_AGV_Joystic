"""Local mission plan and read-only VDA capabilities. No transport or actuation."""
from dataclasses import dataclass
import math
import json
from pathlib import Path

INTENTS = ("Transit", "Lift up", "Lift down")
SCHEMA = "kuka-lab/mission-draft-v1"


def label(value, field):
    if not isinstance(value, str) or not value.strip() or len(value) > 128:
        raise ValueError(f"{field} must be a non-empty string (max 128 characters)")
    return value.strip()


def coord(value, field):
    if isinstance(value, bool):
        raise ValueError(f"Invalid {field}")
    try:
        v = float(value)
    except (ValueError, TypeError, OverflowError):
        raise ValueError(f"Invalid {field}") from None
    if not math.isfinite(v) or abs(v) >= 1e7:
        raise ValueError(f"Invalid {field}")
    return v


@dataclass(frozen=True)
class Visit:
    name: str
    x: float
    y: float
    intent: str = "Transit"

    def __post_init__(self):
        object.__setattr__(self, "name", label(self.name, "Point ID"))
        object.__setattr__(self, "x", coord(self.x, "X"))
        object.__setattr__(self, "y", coord(self.y, "Y"))
        if self.intent not in INTENTS:
            raise ValueError("Unknown task intent")


def draft(serial, map_id, visits):
    """Deliberately NOT an executable VDA order; node/edge IDs remain local."""
    serial, map_id = label(serial, "Robot ID"), label(map_id, "ROS map ID")
    if not 2 <= len(visits) <= 100:
        raise ValueError("Route needs 2–100 visits")
    stations = {}
    for visit in visits:
        if not isinstance(visit, Visit):
            raise ValueError("Invalid visit")
        position = (visit.x, visit.y)
        if visit.name in stations and stations[visit.name] != position:
            raise ValueError(f"Point {visit.name} has conflicting coordinates")
        stations[visit.name] = position
    return {
        "schema": SCHEMA, "draft": True, "robot_id": serial,
        "ros_map_id": map_id, "vda_map_id": None,
        "visits": [{"point_id": v.name, "sequence_id": i*2,
                    "x": v.x, "y": v.y, "intent": v.intent}
                   for i, v in enumerate(visits)],
        "legs": [{"sequence_id": i*2+1, "from_visit": i*2, "to_visit": i*2+2}
                 for i in range(len(visits)-1)],
    }


def load_draft(path, serial):
    path = Path(path)
    if path.stat().st_size > 256000:
        raise ValueError("Mission file too large")
    obj = json.loads(path.read_text(encoding="utf-8-sig"))
    if (not isinstance(obj, dict) or obj.get("schema") != SCHEMA
            or obj.get("draft") is not True or obj.get("robot_id") != serial):
        raise ValueError("Expected a local mission draft for this robot")
    rows = obj.get("visits")
    if not isinstance(rows, list) or not 2 <= len(rows) <= 100:
        raise ValueError("Invalid visits")
    if any(not isinstance(v, dict) for v in rows):
        raise ValueError("Invalid visit")
    visits = [Visit(v.get("point_id"), v.get("x"), v.get("y"), v.get("intent"))
              for v in rows]
    rebuilt = draft(serial, obj.get("ros_map_id"), visits)
    return rebuilt["ros_map_id"], visits


def telemetry_evidence(messages, serial, now):
    """Capture only reports matching the exact robot; no inferred capabilities."""
    result = {}
    for kind in ("connection", "state", "factsheet"):
        record = messages.get(kind)
        if not record:
            continue
        data, retained, received = record
        if not isinstance(data, dict) or str(data.get("serialNumber")) != serial:
            continue
        result[kind] = {"retained": bool(retained), "received_age_s": round(max(0, now-received), 2),
                        "report": data}
    return result


def capabilities(evidence):
    facts = evidence.get("factsheet", {}).get("report", {})
    features = facts.get("protocolFeatures")
    actions = features.get("agvActions") if isinstance(features, dict) else None
    if not isinstance(actions, list):
        return []
    return [a for a in actions if isinstance(a, dict) and isinstance(a.get("actionType"), str)]


def evidence_summary(evidence):
    conn = evidence.get("connection", {})
    state = evidence.get("state", {})
    facts = evidence.get("factsheet", {})
    def report_line(kind, rec, keys):
        if not rec:
            return f"{kind}: no matching report"
        r = rec["report"]
        origin = "retained" if rec["retained"] else "received"
        return f"{kind}: {origin}, {rec['received_age_s']}s ago | " + " | ".join(
            f"{k}={r.get(k, '—')}" for k in keys)
    lines = [report_line("Connection", conn, ("connectionState", "version")),
             report_line("State", state, ("operatingMode", "orderId", "lastNodeId", "driving")),
             report_line("Factsheet", facts, ("version",))]
    pos = state.get("report", {}).get("agvPosition", {})
    if isinstance(pos, dict):
        lines.append(f"VDA map: {pos.get('mapId', '—')} | localized: {pos.get('positionInitialized', '—')}")
    actions = capabilities(evidence)
    lines.append("Advertised actions (not a verification of lift semantics):")
    if not actions:
        lines.append("  No advertised actions received.")
    for action in actions:
        lines.append("  " + json.dumps(action, ensure_ascii=False))
    return "\n".join(lines)
