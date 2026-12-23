"""Read-only inspection of native map packages and recorded scans.
No navigation registration, ROS, map switching or robot control.
"""
from collections import Counter
from dataclasses import dataclass
from pathlib import Path
import math
import json
import re
import tarfile
import tempfile
import zipfile
import xml.etree.ElementTree as ET
import numpy as np
from saved_map import SavedMap
from mapping_preview import decode_preview, MAX_PREVIEW_BYTES

MAX_PACKAGE = 24 * 1024 * 1024
MAX_FILES = 32
MAX_SCAN = 10000
MAX_VERTICES = 10000
MAX_SCANS = 1000


def _read_archive(path):
    if path.stat().st_size > MAX_PACKAGE:
        raise ValueError("Архив слишком большой")
    data = {}
    total = 0
    def add(name, size, read):
        nonlocal total
        if not re.fullmatch(r"[\w. -]+\.(?:pgm|yaml|xml|bin|json)", name, re.I):
            raise ValueError("Ожидаются только обычные файлы карты в корне архива")
        if name in data or size < 0 or len(data) >= MAX_FILES or total+size > MAX_PACKAGE:
            raise ValueError("Неоднозначный или слишком большой архив")
        content = read(size+1)
        if len(content) != size:
            raise ValueError("Неверная длина файла")
        total += size
        data[name] = content
    if zipfile.is_zipfile(path):
        with zipfile.ZipFile(path) as z:
            for info in z.infolist():
                if info.is_dir() or (info.external_attr >> 16) & 0o170000 == 0o120000:
                    raise ValueError("Каталоги и ссылки не поддерживаются")
                with z.open(info) as f:
                    add(info.filename, info.file_size, f.read)
    else:
        with tarfile.open(path, "r:*") as t:
            for info in t:
                if not info.isfile():
                    raise ValueError("Каталоги и ссылки не поддерживаются")
                with t.extractfile(info) as f:
                    add(info.name, info.size, f.read)
    return data


def _finite(values):
    out = tuple(float(v) for v in values)
    if not all(math.isfinite(v) and abs(v) <= 1e7 for v in out):
        raise ValueError("Недопустимое числовое значение графа")
    return out


@dataclass(frozen=True)
class Vertex:
    id: int
    pose: tuple


@dataclass(frozen=True)
class Scan:
    sensor_id: int
    angle_min: float
    angle_step: float
    maximum: float
    ranges: tuple
    intensities: tuple
    laser_pose: tuple
    robot_pose: tuple
    stamp: float

    def endpoints(self):
        r = np.asarray(self.ranges)
        a = self.angle_min + np.arange(len(r))*self.angle_step + self.laser_pose[2]
        good = (r > 0) & (r < self.maximum)
        return np.column_stack((self.laser_pose[0]+r[good]*np.cos(a[good]),
                                self.laser_pose[1]+r[good]*np.sin(a[good])))


def parse_graph(raw):
    vertices, scans, edges, other = [], [], [], Counter()
    seen = set()
    for line in raw.decode("utf-8").splitlines():
        p = line.split()
        if not p or p[0].startswith("#"):
            continue
        if p[0] == "VERTEX2":
            if len(p) != 5 or len(vertices) >= MAX_VERTICES or int(p[1]) in seen:
                raise ValueError("Некорректная вершина VERTEX2")
            v = Vertex(int(p[1]), _finite(p[2:5]))
            vertices.append(v); seen.add(v.id)
        elif p[0] in ("ROBOTLASER70","ROBOTLASER71"):
            if len(p) < 21 or len(scans) >= MAX_SCANS:
                raise ValueError("Некорректная запись ROBOTLASER")
            n = int(p[8])
            if not 0 < n <= MAX_SCAN or len(p) <= 9+n:
                raise ValueError("Неверное количество лучей")
            m = int(p[9+n])
            if not 0 <= m <= MAX_SCAN or len(p) != 10+n+m+11:
                raise ValueError("Неверный формат интенсивностей/поз")
            a,_,step,maximum = _finite(p[2:6])
            if not 0 < step <= math.pi or not 0 < maximum <= 10000:
                raise ValueError("Неверные параметры лидара")
            tail=p[10+n+m:]
            stamp=float(tail[8])
            if not math.isfinite(stamp) or stamp<0: raise ValueError("Некорректная метка времени")
            scans.append(Scan(int(p[0][-2:]),a,step,maximum,_finite(p[9:9+n]),
                              _finite(p[10+n:10+n+m]),_finite(tail[:3]),_finite(tail[3:6]),
                              stamp))
        elif p[0] == "EDGE2" and len(p) >= 3:
            if len(edges) >= MAX_VERTICES*4:
                raise ValueError("Слишком много рёбер")
            edges.append((int(p[1]),int(p[2])))
        else:
            other[p[0]] += 1
    return tuple(vertices),tuple(scans),tuple((a,b) for a,b in edges if a in seen and b in seen),dict(other)


@dataclass(frozen=True)
class Bundle:
    raster: SavedMap
    vertices: tuple
    scans: tuple
    edges: tuple
    notes: tuple
    files: tuple

    def histogram(self):
        h = Counter(self.raster.pixels)
        return {0:h[0],128:h[128],255:h[255],"other":len(self.raster.pixels)-h[0]-h[128]-h[255]}


def load_bundle(path):
    path = Path(path)
    if path.suffix.lower() == ".yaml":
        names = [path.with_suffix(ext) for ext in (".yaml",".pgm",".xml",".bin",".json")]
        data={}
        for p in names:
            if p.exists():
                if p.is_symlink() or p.stat().st_size>MAX_PACKAGE or sum(map(len,data.values()))+p.stat().st_size>MAX_PACKAGE:
                    raise ValueError("Недопустимый размер или ссылка")
                data[p.name]=p.read_bytes()
    else:
        data = _read_archive(path)
    yaml = [n for n in data if n.lower().endswith(".yaml")]
    if len(yaml)!=1:
        raise ValueError("Нужен один YAML-файл карты")
    stem=Path(yaml[0]).stem
    if stem+".pgm" not in data:
        raise ValueError("Отсутствует одноимённый PGM")
    # Only stage the selected files; never extract archive paths.
    with tempfile.TemporaryDirectory() as d:
        for name in (yaml[0],stem+".pgm"):
            (Path(d)/name).write_bytes(data[name])
        raster=SavedMap.load(Path(d)/yaml[0])
    notes=[]
    vertices,scans,edges=(),(),()
    if stem+".bin" in data:
        try:
            vertices,scans,edges,other=parse_graph(data[stem+".bin"])
            if other: notes.append("Нераспознанные записи графа: "+str(other))
        except (ValueError,UnicodeError) as exc:
            notes.append("BIN не разобран: "+str(exc))
    else: notes.append("BIN отсутствует")
    if stem+".xml" in data:
        try:
            xml=data[stem+".xml"]
            if len(xml)>1024*1024 or b"<!DOCTYPE" in xml.upper() or b"<!ENTITY" in xml.upper():
                raise ValueError("Неподдерживаемый XML")
            root=ET.fromstring(xml)
            notes.append("XML: "+root.tag+"; элементов в разделах "+str(sum(len(x) for x in root)))
        except (ValueError,ET.ParseError) as exc: notes.append("XML: "+str(exc))
    else: notes.append("XML отсутствует")
    jsons=[n for n in data if n.endswith(".json")]
    if not jsons: notes.append("Навигационный JSON отсутствует в комплекте")
    for n in jsons:
        try:
            obj=json.loads(data[n])
            notes.append(n+": синтаксис JSON корректен, схема не проверена" if isinstance(obj,(dict,list)) else n+": неожиданный тип JSON")
        except (ValueError,UnicodeError,RecursionError): notes.append(n+": невалидный JSON")
    return Bundle(raster,vertices,scans,edges,tuple(notes),tuple(sorted(data)))


def pixel_xy(raster, points):
    """Continuous image-edge coordinates from map-local metres via YAML origin."""
    points=np.asarray(points,dtype=float).reshape(-1,2)
    x,y,a=raster.origin
    p=points-np.array([x,y])
    c,s=math.cos(a),math.sin(a)
    return np.column_stack(((c*p[:,0]+s*p[:,1])/raster.resolution,
                            raster.height-(-s*p[:,0]+c*p[:,1])/raster.resolution))


def pixel_cell(raster, point):
    p=pixel_xy(raster,[point])[0]
    # At exact grid boundaries, the lower-left convention selects floor(y-up).
    x=math.floor(p[0]);y=raster.height-1-math.floor(raster.height-p[1])
    return (x,y) if 0<=x<raster.width and 0<=y<raster.height else None


@dataclass(frozen=True)
class Match:
    total: int
    in_map: int
    matched: int
    threshold_m: float


def match_points(raster,points,threshold=.15):
    """Endpoint-to-black-cell distance on a discretized raster, not pose estimation."""
    p=np.asarray(points,dtype=float).reshape(-1,2)
    if len(p)>50000 or not np.isfinite(p).all() or not math.isfinite(threshold) or threshold<=0:
        raise ValueError("Некорректные точки/порог")
    radius=math.floor(threshold/raster.resolution+1e-8)
    if radius>32: raise ValueError("Слишком мелкий растр для проверки")
    pix=pixel_xy(raster,p)
    x=np.floor(pix[:,0]).astype(int); y=raster.height-1-np.floor(raster.height-pix[:,1]).astype(int)
    valid=(0<=x)&(x<raster.width)&(0<=y)&(y<raster.height)
    x,y=x[valid],y[valid]
    raster_array=np.frombuffer(raster.pixels,np.uint8).reshape(raster.height,raster.width)
    hit=np.zeros(len(x),dtype=bool)
    for dy in range(-radius,radius+1):
        for dx in range(-radius,radius+1):
            if math.hypot(dx,dy)*raster.resolution>threshold+1e-8:continue
            i,j=x+dx,y+dy
            good=(0<=i)&(i<raster.width)&(0<=j)&(j<raster.height)
            hit[good] |= raster_array[j[good],i[good]]==0
    return Match(len(p),int(valid.sum()),int(hit.sum()),threshold)


def load_nng_capture(path):
    """Select the first decodable point-bearing frame, no extraction."""
    path=Path(path)
    if path.stat().st_size>MAX_PACKAGE: raise ValueError("Слишком большой NNG-архив")
    with zipfile.ZipFile(path) as z:
        infos=z.infolist()
        if len(infos)>100 or sum(i.file_size for i in infos)>64*1024*1024:
            raise ValueError("Слишком большой NNG-архив")
        for i in sorted(infos,key=lambda i:i.filename):
            if not re.fullmatch(r"frame_\d+\.bin",i.filename) or i.file_size>MAX_PREVIEW_BYTES:continue
            f=decode_preview(z.read(i))
            if f and f.points and f.pose_hint is not None:return i.filename,f
    raise ValueError("Нет декодируемого кадра с точками и позой")


def nng_translation_hypothesis(frame,vertex):
    """Assume point axes already match saved map; translate pose origins only."""
    p=np.asarray(frame.points)
    return p+np.asarray(vertex.pose[:2])-np.asarray(frame.pose_hint[:2])
