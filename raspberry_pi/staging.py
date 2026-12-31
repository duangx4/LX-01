"""Two-pass staging. A previous placement never substitutes for a current base check."""
from dataclasses import dataclass
import math

from .roughing import transfer


@dataclass(frozen=True)
class StackSample:
    ms: int
    ring: int
    lower_id: int
    upper_id: int
    lower_colour: int
    upper_colour: int
    lower_radial_mm: float
    lower_height_mm: float
    offset_mm: float
    separation_mm: float
    tilt_deg: float
    grounded: bool
    supported: bool
    other_contact: bool


class Staging:
    def __init__(self, arm, ring_offset, observe_layers, *, take_site=None):
        self.arm = arm
        self.ring_offset = ring_offset
        self.observe_layers = observe_layers
        self.take_site = take_site
        self.bases = {}

    def place_staging(self, tray, colour, ring):
        if self.take_site is not None:
            site = self.take_site(ring)
            if site is None:
                raise RuntimeError('staging_mark_missing')
            if (not all(map(math.isfinite, site.ground)) or (site.cap is None) != (site.colour is None)
                    or (site.cap is not None and not math.dist(site.ground, site.cap) <= .010)):
                raise RuntimeError('staging_base_unconfirmed')
            layers = () if site.cap is None else (site.colour,)
            aim = site.ground if site.cap is None else site.cap
        else:
            aim = self.ring_offset(ring)
            if aim is None:
                raise RuntimeError('staging_mark_missing')
            # An empty tuple means observed clear. None means no reliable view.
            layers = self.observe_layers(ring)
        if ring not in self.bases:
            if layers != ():
                raise RuntimeError('staging_empty_unconfirmed')
            transfer(self.arm, ('tray', tray), ('staging', ring), colour, drop=aim)
            self.bases[ring] = colour
        else:
            if self.bases[ring] != colour or layers != (colour,):
                raise RuntimeError('staging_base_unconfirmed')
            transfer(self.arm, ('tray', tray), ('stack', ring), colour, drop=aim)
            try:
                self._settle(ring, colour)
            except Exception:
                self.arm.hold()
                raise
        return True

    def _settle(self, ring, colour):
        # Same 600 ms window and joint support threshold as lx01_stack.
        previous = self.arm.now_ms()
        pair = None
        supported = 0
        for _ in range(150):
            s = self.arm.sample_stack()
            if s is None or s.ms != previous + 4:
                raise RuntimeError('stack_feedback_gap')
            previous = s.ms
            if pair is None:
                pair = s.lower_id, s.upper_id
            if not (s.ring == ring and s.lower_colour == s.upper_colour == colour
                    and s.lower_id != s.upper_id and pair == (s.lower_id, s.upper_id)
                    and not s.other_contact and 0 <= s.lower_radial_mm <= 10.
                    and abs(s.lower_height_mm - 30.) <= 1.5 and 0 <= s.offset_mm <= 10.
                    and abs(s.separation_mm - 60.) <= 1.5 and 0 <= s.tilt_deg <= 3.):
                raise RuntimeError('stack_unstable')
            supported += int(s.grounded and s.supported)
        if supported < 120:
            raise RuntimeError('stack_support_unconfirmed')
