"""Map physical keys to explicit control intent and existing transport tokens.

Transport tokens are scoped by axis: Q/E on the wire remain tray commands.
No change to the robot protocol or to bench preflight.
"""
from typing import NamedTuple


class KeyAction(NamedTuple):
    axis: str
    wire: str
    intent: str


KEY_ACTIONS = {
    "W": KeyAction("combined_chassis", "W", "forward"),
    "A": KeyAction("combined_chassis", "A", "turn_left"),
    "S": KeyAction("combined_chassis", "S", "reverse"),
    "D": KeyAction("combined_chassis", "D", "turn_right"),
    "Q": KeyAction("combined_chassis", "A", "spin_left"),
    "E": KeyAction("combined_chassis", "D", "spin_right"),
    "LEFT": KeyAction("tray_hold", "Q", "tray_left"),
    "RIGHT": KeyAction("tray_hold", "E", "tray_right"),
    "UP": KeyAction("lift_cycle", "UP", "lift_up"),
    "DOWN": KeyAction("lift_cycle", "DOWN", "lift_down"),
}

PHYSICAL_KEYS = tuple(KEY_ACTIONS)
PHYSICAL_TO_WIRE = {key: action.wire for key, action in KEY_ACTIONS.items()}


def combined_action(physical):
    action = KEY_ACTIONS.get(physical)
    return (action.axis, action.wire) if action else (None, None)


def spin_intent(physical):
    """Display-only intention; never treat it as wheel feedback."""
    action = KEY_ACTIONS.get(physical)
    if action and action.intent == "spin_left":
        return "Q: разворот на месте влево"
    if action and action.intent == "spin_right":
        return "E: разворот на месте вправо"
    return None


def motion_key(event, *, windows):
    """Normalize Tk's Windows virtual-key code independently of text layout.

    This is only an input label; the existing physical-hold/focus guards still
    decide whether a key may start or renew a real command.
    """
    symbol = str(event.keysym).upper()
    if windows:
        codes = {ord(key): key for key in "WASDQE"}
        codes.update({0x25: "LEFT", 0x26: "UP", 0x27: "RIGHT", 0x28: "DOWN"})
        return codes.get(getattr(event, "keycode", None), symbol)
    return symbol
