"""Environment-only turntable motion; never imported by the arm controller.

The rule bounds revolution time to 6..10s, but leaves dwell/stop error to the
venue. Dwell, direction, phase and ideal material retention are explicit
experimental assumptions, not measured contact dynamics.
"""
from __future__ import annotations
import math


class TurntableMotion:
    def __init__(self,*,period_s=8.,dwell_s=12.,direction=1,stop_offset_rad=.17,time_offset_s=2.3):
        values=(period_s,dwell_s,stop_offset_rad,time_offset_s)
        if not all(math.isfinite(v) for v in values) or not 6<=period_s<=10 or not 0<=dwell_s<=30 or direction not in (-1,1) or time_offset_s<0:
            raise ValueError('invalid experimental turntable parameters')
        self.period=period_s;self.dwell=dwell_s;self.direction=direction
        self.offset=stop_offset_rad;self.time_offset=time_offset_s

    def angle(self,time_s):
        if not math.isfinite(time_s) or time_s<0:raise ValueError('invalid turntable time')
        cycles,remainder=divmod(time_s+self.time_offset,self.period+self.dwell)
        return self.offset+self.direction*2*math.pi*(cycles+min(remainder/self.period,1.))
