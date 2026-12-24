"""Read-only, robot-centred map model and local draft waypoints."""
from dataclasses import dataclass
from collections import deque
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET
from robot_shadow import number

@dataclass(frozen=True)
class Viewport:
    pose: tuple
    width: float
    height: float
    scale: float

    def screen(self, x, y):
        px, py, yaw = self.pose
        dx, dy = x-px, y-py
        c, s = math.cos(yaw), math.sin(yaw)
        return self.width/2+(s*dx-c*dy)*self.scale, self.height/2-(c*dx+s*dy)*self.scale

    def world(self, sx, sy):
        x, y, yaw = self.pose
        right=(sx-self.width/2)/self.scale
        forward=(self.height/2-sy)/self.scale
        c,s=math.cos(yaw),math.sin(yaw)
        return x+c*forward+s*right, y+s*forward-c*right

    def bounds(self):
        corners=[self.world(x,y) for x in (0,self.width) for y in (0,self.height)]
        return min(p[0] for p in corners),max(p[0] for p in corners),min(p[1] for p in corners),max(p[1] for p in corners)


def map_identifier(records, now):
    ids=set()
    for topic,key in (("app_running_status","current_map"),("localizer_pose","map_id")):
        record=records.get(topic)
        if record and 0 <= now-record[1] <= 5:
            val=record[0].get(key)
            if type(val) in (str,int) and str(val).strip():
                ids.add(str(val).strip())
    return next(iter(ids)) if len(ids)==1 else None


class MapState:
    def __init__(self):
        self.map_id=None
        self.pose=None
        self.live=False
        self.path=deque(maxlen=1500)
        self.waypoints=[]
        self.grid=None

    def observe(self, pose, map_id):
        if map_id is not None and map_id!=self.map_id:
            self.map_id=map_id
            self.pose=None
            self.path.clear()
            self.waypoints.clear()
        if pose is None or map_id is None:
            if self.live:
                self.path.append(None)
            self.live=False
            return
        self.pose=pose
        self.live=True
        if not self.path or self.path[-1] is None or math.dist(self.path[-1],pose[:2])>=.015:
            self.path.append(pose[:2])

    def disconnect(self,clear_map=False):
        self.observe(None,None)
        self.pose=None
        self.map_id=None
        self.path.clear()
        self.waypoints.clear()
        if clear_map: self.grid=None

    def add_waypoint(self, view, sx, sy):
        if not self.live or self.pose is None or not self.map_id or view.pose!=self.pose or len(self.waypoints)>=100:
            return False
        p=view.world(sx,sy)
        if not all(math.isfinite(x) and abs(x)<1e7 for x in p):
            return False
        self.waypoints.append(p)
        return True

    def segments(self):
        result=[]; segment=[]
        for point in self.path:
            if point is None:
                if len(segment)>1: result.append(segment)
                segment=[]
            else:
                segment.append(point)
        if len(segment)>1: result.append(segment)
        return result


@dataclass(frozen=True)
class OccupancyMap:
    map_id: str
    runs: tuple

    @classmethod
    def load(cls, path):
        path=Path(path)
        if path.stat().st_size>8_000_000: raise ValueError("Map file exceeds 8 MB")
        raw=json.loads(path.read_text(encoding="utf-8-sig"))
        if not isinstance(raw,dict): raise ValueError("Expected map object")
        mid=raw.get("map_id")
        w,h=raw.get("width"),raw.get("height")
        r=number(raw.get("resolution")); origin=raw.get("origin"); data=raw.get("data")
        if not isinstance(mid,str) or not mid.strip() or type(w) is not int or type(h) is not int or not (0<w<=2000 and 0<h<=2000 and w*h<=500000):
            raise ValueError("Invalid map ID or dimensions")
        if r is None or not .001<=r<=10 or not isinstance(origin,list) or len(origin)!=3 or any(number(v) is None or abs(v)>1e7 for v in origin):
            raise ValueError("Invalid map resolution or origin")
        if not isinstance(data,list) or len(data)!=w*h or any(type(v) is not int or not -1<=v<=100 for v in data):
            raise ValueError("Invalid occupancy data")
        x,y,a=origin; c,s=math.cos(a),math.sin(a)
        def world(i,j):
            return (x+r*(c*i-s*j),y+r*(s*i+c*j))
        runs=[]
        # Only known occupied cells are drawn. Unknown/free are visibly unfilled.
        for j in range(h):
            i=0
            while i<w:
                if data[j*w+i]<50: i+=1; continue
                start=i
                while i<w and data[j*w+i]>=50: i+=1
                runs.append((world(start,j),world(i,j),world(i,j+1),world(start,j+1)))
                if len(runs)>15000: raise ValueError("Map too fragmented for desktop rendering")
        return cls(mid.strip(),tuple(runs))


# Device dimensions from the supplied 600i-3-D ApplicationModuleConfig.xml.
# Visual chassis extent only: no payload, safety field or collision clearance.
AGV_LENGTH_M = .980
AGV_WIDTH_M = .650


class AgvIcon:
    """Render a stylized chassis inside its metric, centre-anchored extent."""
    length_m = AGV_LENGTH_M
    width_m = AGV_WIDTH_M
    def __init__(self):
        root=ET.parse(Path(__file__).with_name("assets")/"agv_top.svg").getroot()
        self.shapes=[(node.tag.rsplit("}",1)[-1],node.attrib) for node in root]
        self.svg_x, self.svg_y, self.svg_w, self.svg_h = map(float, root.attrib["viewBox"].split())

    def bounds(self, x, y, pixels_per_meter):
        """Chassis-aligned bounding rectangle, in screen pixels."""
        if not math.isfinite(pixels_per_meter) or pixels_per_meter <= 0:
            raise ValueError("Invalid map scale")
        half_w = self.width_m * pixels_per_meter / 2
        half_l = self.length_m * pixels_per_meter / 2
        return x-half_w, y-half_l, x+half_w, y+half_l

    def draw(self, canvas, x, y, pixels_per_meter=100.):
        x0,y0,x1,y1 = self.bounds(x,y,pixels_per_meter)
        # Exact metric exterior; the artwork is normalized to this extent.
        canvas.create_rectangle(x0,y0,x1,y1,fill="#060b11",outline="#516578",
                                tags=("agv_chassis_extent",))
        sx,sy=(x1-x0)/self.svg_w,(y1-y0)/self.svg_h
        def p(px,py): return x0+(px-self.svg_x)*sx,y0+(py-self.svg_y)*sy
        for tag,a in self.shapes:
            color=a.get("fill",""); outline=a.get("stroke","")
            if tag=="rect":
                px,py,w,h=(float(a[k]) for k in ("x","y","width","height"))
                r=min(float(a.get("rx",0)),w/2,h/2)
                if r:
                    points=[(px+r,py),(px+w-r,py),(px+w,py),(px+w,py+r),(px+w,py+h-r),(px+w,py+h),(px+w-r,py+h),(px+r,py+h),(px,py+h),(px,py+h-r),(px,py+r),(px,py),(px+r,py)]
                    canvas.create_polygon(*[v for pt in points for v in p(*pt)],smooth=True,splinesteps=12,fill=color,outline=outline)
                else:
                    canvas.create_rectangle(*p(px,py),*p(px+w,py+h),fill=color,outline=outline)
            elif tag=="circle":
                px,py,r=(float(a[k]) for k in ("cx","cy","r"))
                canvas.create_oval(*p(px-r,py-r),*p(px+r,py+r),fill=color,outline=outline)
            elif tag=="polygon":
                pts=[p(*map(float,xy.split(","))) for xy in a["points"].split()]
                canvas.create_polygon(*[v for pt in pts for v in pt],fill=color,outline=outline)
