"""Offline-only frontier candidate planning on verified-format saved PGM rasters.

No ROS/MQTT, actuator access, route export, or live localization. The geometric
buffer is a visualization assumption, not a validated safety clearance.
"""
from array import array
from collections import deque
from dataclasses import dataclass
from typing import Optional
import math
from map_view import AGV_LENGTH_M, AGV_WIDTH_M

MAX_PLAN_CELLS = 250_000
PREVIEW_BUFFER_M = .10


@dataclass(frozen=True)
class ExplorationPlan:
    path: tuple
    frontier: Optional[tuple]
    status: str
    observed_percent: float
    radius_cells: int


def plan_frontier(model, start, excluded=()):
    """Find a reachable viewpoint near a free/unknown boundary.

    Only exact white (255) is traversable; exact gray (128) is unknown.
    Other shades, black and the image exterior are blocked. A square
    erosion contains the circumscribed chassis circle in every orientation.
    Paths are four-connected and remain in this eroded known-free mask.
    """
    w, h, res = model.width, model.height, model.resolution
    n = w*h
    if not (0 < w and 0 < h and 0 < n <= MAX_PLAN_CELLS
            and len(model.pixels) == n and math.isfinite(res) and .001 <= res <= 10):
        raise ValueError("Unsupported raster size/metadata for offline exploration")
    if len(start) != 2 or any(type(v) is not int for v in start):
        raise ValueError("Place an integer-pixel reference first")
    x, y = start
    if not (0 <= x < w and 0 <= y < h):
        raise ValueError("Reference outside raster")
    excluded = set(excluded)
    pixels = model.pixels
    free = pixels.count(255)
    observed = 100.0*(free+pixels.count(0))/n
    radius = math.ceil((math.hypot(AGV_LENGTH_M, AGV_WIDTH_M)/2+PREVIEW_BUFFER_M)/res+.5)
    def result(status, path=(), frontier=None):
        return ExplorationPlan(path, frontier, status, observed, radius)
    if 2*radius+1 > min(w,h):
        return result("Raster too small for reference footprint")
    # Summed-area table: footprint queries are constant time.
    stride = w+1
    integral = array("I", [0])*((w+1)*(h+1))
    for yy in range(h):
        acc = 0
        for xx in range(w):
            acc += pixels[yy*w+xx] == 255
            integral[(yy+1)*stride+xx+1] = integral[yy*stride+xx+1]+acc
    allowed = bytearray(n)
    area = (2*radius+1)**2
    for yy in range(radius,h-radius):
        top, bottom = (yy-radius)*stride, (yy+radius+1)*stride
        for xx in range(radius,w-radius):
            left,right = xx-radius,xx+radius+1
            if integral[bottom+right]-integral[top+right]-integral[bottom+left]+integral[top+left] == area:
                allowed[yy*w+xx] = 1
    src = y*w+x
    if not allowed[src]:
        return result("Reference footprint crosses blocked or unknown cells")
    def neighbors(i):
        xx, yy = i%w, i//w
        if xx: yield i-1
        if xx+1<w: yield i+1
        if yy: yield i-w
        if yy+1<h: yield i+w

    # Distance to nearest frontier through observed free cells only.
    distance = array("i", [-1])*n
    frontier_of = array("i", [-1])*n
    queue = deque()
    for i, p in enumerate(pixels):
        if p == 255 and any(pixels[j] == 128 for j in neighbors(i)):
            distance[i] = 0
            frontier_of[i] = i
            queue.append(i)
    if not queue:
        return result("No free/unknown boundary in the raster")
    # A geometric preview horizon, not a sensor visibility guarantee.
    horizon = 2*radius+math.ceil(.5/res)
    while queue:
        i = queue.popleft()
        if distance[i] >= horizon:
            continue
        for j in neighbors(i):
            if pixels[j] == 255 and distance[j] < 0:
                distance[j] = distance[i]+1
                frontier_of[j] = frontier_of[i]
                queue.append(j)

    parent = array("i", [-1])*n
    parent[src] = src
    queue.append(src)
    best = None
    while queue:
        i = queue.popleft()
        # BFS order breaks ties in favor of a shorter path from the reference.
        if distance[i] >= 0 and (i%w, i//w) not in excluded and (best is None or distance[i] < distance[best]):
            best = i
        for j in neighbors(i):
            if allowed[j] and parent[j] < 0:
                parent[j] = i
                queue.append(j)
    if best is None:
        return result("No reachable frontier viewpoint in known free cells")
    coords = lambda i: (i%w, i//w)
    frontier = coords(frontier_of[best])
    route = [coords(best)]
    while best != src:
        best = parent[best]
        route.append(coords(best))
    route.reverse()
    if len(route) == 1:
        return result("Reference already at the closest reachable viewpoint", tuple(route), frontier)
    return result("Offline candidate only", tuple(route), frontier)
