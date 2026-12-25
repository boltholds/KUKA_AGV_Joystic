"""Physical keyboard mapping for the main combined mode, separate from wire keys."""
from main_bench import axis_mode

PHYSICAL_TO_WIRE={"W":"W","A":"A","S":"S","D":"D","Q":"A","E":"D",
                  "LEFT":"Q","RIGHT":"E","UP":"UP","DOWN":"DOWN"}
PHYSICAL_KEYS=tuple(PHYSICAL_TO_WIRE)

def combined_action(physical):
    wire=PHYSICAL_TO_WIRE.get(physical)
    return (axis_mode(wire),wire) if wire is not None else (None,None)
