"""Synthetic exploration cycle; ideal observations, no access to real maps or robots."""
import math
import numpy as np
from auto_mapping import Raster, scenario, observe
from survey_se2 import plan_se2, footprint, turn_mask, ANGLE, DIRECTIONS, heading_index

MAX_ROUTES=100
MAX_STEPS=10_000


class SurveyCycle:
    def __init__(self):
        self.truth,start=scenario()
        self.pose=(*start,0.)
        self.observed=bytearray([128])*len(self.truth.pixels)
        self.trace=[self.pose]
        self.path=()
        self.report=None
        self.candidate=None
        self.phase='ready'
        self.status='Готово к поиску'
        self.excluded=set()
        self.replans=self.completed=self.turns=self.scans=0
        self.distance_m=0.
        self.gain=self.total_gain=self.route_gain=0
        self.scan()

    @property
    def finished(self): return self.phase=='finished'

    @property
    def observed_percent(self):
        return 100*(len(self.observed)-self.observed.count(128))/len(self.observed)

    def raster(self):
        return Raster(self.truth.width,self.truth.height,self.truth.resolution,bytes(self.observed))

    def scan(self):
        self.gain=observe(self.truth,self.observed,self.pose[:2])
        self.scans+=1; self.total_gain+=self.gain
        return self.gain

    def stop(self,reason):
        self.phase='finished'; self.status=reason
        self.path=(); self.candidate=None

    def propose(self):
        """Plan only with the current observed raster; do not move or scan."""
        if self.phase!='ready': return False
        if self.replans>=MAX_ROUTES or len(self.trace)>=MAX_STEPS:
            self.stop('Достигнут лимит симуляции'); return False
        self.report=plan_se2(self.raster(),self.pose[:2],self.pose[2],
                             excluded_clusters=self.excluded,require_translation=True)
        self.replans+=1
        if not self.report.candidates:
            self.stop(self.report.status+' · неизвестные зоны могут оставаться')
            return False
        self.phase='confirm'
        self.select(0)
        return True

    def select(self,index):
        if self.phase!='confirm' or not 0<=index<len(self.report.candidates): return False
        self.candidate=self.report.candidates[index]
        self.path=self.candidate.poses[1:]
        self.status='Цель предложена · требуется подтверждение'
        return True

    def approve(self):
        if self.phase!='confirm' or not self.path: return False
        self.phase='moving'
        self.status='Виртуальное перемещение'
        self.route_gain=0
        return True

    def step(self):
        """Execute one confirmed synthetic primitive and observe its endpoint."""
        if self.phase!='moving': return False
        if len(self.trace)>=MAX_STEPS:
            self.stop('Достигнут лимит шагов'); return False
        x,y,yaw=self.pose; u,v,z=self.path[0]
        w,h=self.truth.width,self.truth.height; res=self.truth.resolution
        free=np.frombuffer(self.raster().pixels,dtype=np.uint8).reshape(h,w)==255
        delta=(z-yaw+math.pi)%math.tau-math.pi
        if not (0<=u<w and 0<=v<h and footprint(free,res,yaw)[y,x]):
            self.stop('Внутренняя проверка: исходная поза заблокирована'); return False
        if (u,v)==(x,y):
            if not (0<abs(delta)<=ANGLE+1e-8 and turn_mask(free,res,yaw,delta)[y,x]):
                self.stop('Внутренняя проверка: недопустимый разворот'); return False
            self.turns+=1
        else:
            dx,dy=DIRECTIONS[heading_index(yaw)]
            if (abs(delta)>1e-8 or (u-x,v-y) not in ((dx,dy),(-dx,-dy))
                    or not footprint(free,res,z)[v,u]):
                self.stop('Внутренняя проверка: недопустимое перемещение'); return False
            self.distance_m+=res*math.hypot(u-x,v-y)
        self.pose=(u,v,z); self.trace.append(self.pose); self.path=self.path[1:]
        self.route_gain+=self.scan()
        if not self.path:
            self.completed+=1
            if self.route_gain:
                # Frontier labels only stable on an unchanged raster.
                self.excluded.clear()
            else:
                self.excluded.add(self.candidate.cluster)
            self.status=f'Цель достигнута · новых ячеек {self.route_gain}'
            self.candidate=None; self.phase='ready'
        return True
