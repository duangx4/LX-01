"""Repeating, per-revolution dwell schedule for an offline plant and its judge."""
import math

from simulation.webots.mecanum.raw_turntable import TurntableMotion


class DwellCycle(TurntableMotion):
    def __init__(self, dwells_ms, **kwargs):
        if (not isinstance(dwells_ms, (tuple, list)) or not dwells_ms or
                any(type(t) is not int or not 0 <= t <= 30000 for t in dwells_ms)):
            raise ValueError('invalid turntable dwell sequence')
        super().__init__(dwell_s=dwells_ms[0]/1000, **kwargs)
        self.dwells_ms = tuple(dwells_ms)
        self.cycle_s = len(self.dwells_ms)*self.period+sum(self.dwells_ms)/1000

    def angle(self, time_s):
        if not math.isfinite(time_s) or time_s < 0:
            raise ValueError('invalid turntable time')
        cycles, remaining = divmod(time_s+self.time_offset, self.cycle_s)
        turns = cycles*len(self.dwells_ms)
        for dwell in self.dwells_ms:
            span = self.period+dwell/1000
            if remaining <= span:
                return self.offset + self.direction*math.tau*(turns+min(remaining/self.period, 1.))
            turns += 1
            remaining -= span
        return self.offset + self.direction*math.tau*turns  # Roundoff at wrap.


def turntable(offset, period, direction, dwells_ms=None):
    params = dict(time_offset_s=offset, stop_offset_rad=.02, period_s=period, direction=direction)
    return TurntableMotion(**params) if dwells_ms is None else DwellCycle(dwells_ms, **params)
