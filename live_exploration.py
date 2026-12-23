"""Read-only planning on a frozen native mapper frame, never a navigation target."""
from dataclasses import dataclass, replace
import math
from exploration import MAX_PLAN_CELLS, plan_frontier

MAX_AGE = 3.0
MAX_VIEW_CELLS = 4_000_000


@dataclass(frozen=True)
class Snapshot:
    sequence: int
    received: float
    frame: object

    @property
    def grid(self):
        return self.frame.grid

    def projected_pose(self):
        """Hypothesis ONLY: offset = lower-left raster corner, y points up.

        Neither the protobuf descriptor nor the available point-only captures
        establishes this convention. No ROS/VDA coordinates are used.
        """
        p = self.frame.pose_hint
        if p is None:
            return None
        g = self.grid
        x = (p[0] - g.offset[0]) / g.resolution
        y = (p[1] - g.offset[1]) / g.resolution
        if not (math.isfinite(x) and math.isfinite(y) and 0 <= x < g.width and 0 <= y < g.height):
            return None
        return math.floor(x), g.height - 1 - math.floor(y)

    def plan(self, reference):
        # Retain exact bytes for display; intermediate grayscale is unknown.
        normalized = self.grid.pixels.translate(bytes(0 if i==0 else 255 if i==255 else 128 for i in range(256)))
        return plan_frontier(replace(self.grid,pixels=normalized), reference)


def capture_snapshot(record, now, *, view_only=False):
    """Use one timestamped raw NNG frame; don't join pose and grid from other frames."""
    if record is None:
        raise ValueError("Нет кадра NNG с матрицей занятости")
    sequence, received, frame = record
    if not math.isfinite(now-received) or not 0 <= now-received <= MAX_AGE:
        raise ValueError("Кадр растра устарел — дождитесь нового")
    g = frame.grid
    if g is None or not g.pixels:
        raise ValueError("Есть облако точек, но нет матрицы занятости")
    if not g.raster_ready or g.width*g.height > (MAX_VIEW_CELLS if view_only else MAX_PLAN_CELLS):
        raise ValueError("Неподдерживаемые размер, разрешение или формат растра")
    if not all(math.isfinite(v) for v in g.offset):
        raise ValueError("Некорректное смещение растра")
    if not set(g.pixels) & {0, 128, 255}:
        raise ValueError("Неизвестная кодировка занятости — планирование недоступно")
    return Snapshot(sequence, received, frame)
