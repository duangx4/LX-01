"""Short-lived lidar free-space evidence; no map/scene truth inputs.

This sampled monitor is a simulation experiment for static obstacles. It is
not a certified collision prevention system or a dynamic occupancy mapper.
"""
from __future__ import annotations
import math
from .core import integrate


class Coverage:
    cell = .01
    max_age_s = 3.
    horizon_s = .4

    def __init__(self, offset=(.155,0.)):
        self.offset=offset
        self.free={}
        self.last_time=None
        self.frames=0
        self.fault=None

    def observe(self, ranges, pose, timestamp, *, offset=None, allow_same_timestamp=False,sensor_yaw=0.,field_of_view=2*math.pi, expected=720, min_range=.02, max_range=2.5, allow_unknown=False, range_margin=0.):
        if (len(pose)!=3 or len(ranges)!=expected or expected<3 or not all(math.isfinite(v) for v in (*pose,timestamp,sensor_yaw,field_of_view)) or not 0<field_of_view<=2*math.pi or
                self.last_time is not None and (timestamp<self.last_time or
                    (timestamp==self.last_time and not allow_same_timestamp)) or
                any(v!=math.inf and not (allow_unknown and v==0) and (not math.isfinite(v) or not min_range<=v<=max_range) for v in ranges)):
            self.fault='invalid_scan'
            return False
        c,s=math.cos(pose[2]),math.sin(pose[2])
        sensor_offset=self.offset if offset is None else offset
        ox=pose[0]+c*sensor_offset[0]-s*sensor_offset[1]
        oy=pose[1]+s*sensor_offset[0]+c*sensor_offset[1]
        self.free={key:t for key,t in self.free.items() if timestamp-t<=self.max_age_s}
        for ix in range(math.floor((ox-.55)/self.cell),math.ceil((ox+.55)/self.cell)):
            for iy in range(math.floor((oy-.55)/self.cell),math.ceil((oy+.55)/self.cell)):
                dx,dy=(ix+.5)*self.cell-ox,(iy+.5)*self.cell-oy
                distance=math.hypot(dx,dy)
                if not min_range<=distance<=.52: continue
                bearing=math.atan2(dy,dx)-pose[2]-sensor_yaw
                bearing=math.atan2(math.sin(bearing),math.cos(bearing))
                if abs(bearing)>field_of_view/2:continue
                beam=math.floor((field_of_view/2-bearing)/(field_of_view/expected))
                if field_of_view<2*math.pi and not 1<=beam<=expected-2:continue
                beam%=expected
                # Neighbouring rays and 15mm end clearance cover cell-centre
                # quantisation and angular gaps in this small-pillar fixture.
                limit=min(ranges[(beam+j)%expected] for j in (-1,0,1))
                if distance+.015+range_margin < min(limit,.55):self.free[ix,iy]=timestamp
        self.last_time=timestamp
        self.fault=None
        self.frames+=1
        return True

    def permits(self, pose, command, now, params):
        if not all(math.isfinite(v) for v in (*pose,*command,now)):
            return {'allowed':False,'reason':'invalid_motion'}
        if not any(abs(v)>1e-12 for v in command):
            return {'allowed':True,'reason':'stopped','checked':0}
        if self.fault is not None or self.last_time is None or not 0<=now-self.last_time<=.25:
            return {'allowed':False,'reason':'missing_or_stale_scan'}
        c,s=math.cos(pose[2]),math.sin(pose[2])
        lx,ly=params['length_m'],params['width_m']
        nx,ny=math.ceil(lx/.01),math.ceil(ly/.01)
        checked=0
        # The full sampled volume, not just the centre ray or target point.
        for t in (.1,.2,self.horizon_s):
            future=integrate(pose,[v*t for v in command])
            fc,fs=math.cos(future[2]),math.sin(future[2])
            for i in range(nx+1):
                x=-lx/2+lx*i/nx
                for j in range(ny+1):
                    y=-ly/2+ly*j/ny
                    wx,wy=future[0]+fc*x-fs*y,future[1]+fs*x+fc*y
                    dx,dy=wx-pose[0],wy-pose[1]
                    bx,by=c*dx+s*dy,-s*dx+c*dy
                    if abs(bx)<=lx/2+1e-9 and abs(by)<=ly/2+1e-9:continue
                    checked+=1
                    key=(math.floor(wx/self.cell),math.floor(wy/self.cell))
                    stamp=self.free.get(key)
                    if stamp is None or not 0<=now-stamp<=self.max_age_s:
                        return {'allowed':False,'reason':'unobserved_sweep','point_m':[wx,wy],'checked':checked}
        return {'allowed':True,'reason':'observed_sweep','checked':checked}
