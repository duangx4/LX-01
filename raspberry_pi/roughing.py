"""Roughing and the shared feedback-driven transfer sequence."""
from dataclasses import dataclass


@dataclass(frozen=True)
class Contact:
    ms: int
    colour: int
    jaws: int  # Number of contacting fingers.
    support: tuple[str, int] | None
    bottom_gap_mm: float | None
    rise_mm: float
    aligned: bool = False
    base_colour: int | None = None
    base_grounded: bool = False

    def seated(self, site):
        return (self.support == site and self.bottom_gap_mm is not None
                and (site[0] != 'stack' or (self.base_grounded and self.base_colour == self.colour))
                and abs(self.bottom_gap_mm) <= 1.)


@dataclass(frozen=True)
class Landing:
    ms: int
    site: tuple[str, int]
    colour: int
    radial_mm: float
    height_mm: float
    tilt_deg: float


class Roughing:
    """Commands start a phase; sample() supplies the next 4 ms observation."""

    def __init__(self, arm, ring_offset, observe_piece, *, take_site=None):
        self.arm = arm
        self.ring_offset = ring_offset
        self.observe_piece = observe_piece
        self.take_site = take_site

    def place_roughing(self, tray, colour, ring):
        return self._transfer(('tray', tray), ('ring', ring), colour)

    def recover_roughing(self, tray, colour, ring):
        return self._transfer(('ring', ring), ('tray', tray), colour)

    def _transfer(self, source, target, colour):
        arm = self.arm
        ring = source if source[0] == 'ring' else target
        if self.take_site is not None:
            site = self.take_site(ring[1])
            if site is None:
                raise RuntimeError('roughing_mark_missing')
            if target == ring and (site.colour is not None or site.cap is not None):
                raise RuntimeError('roughing_empty_unconfirmed')
            aim = site.ground
        else:
            aim = self.ring_offset(ring[1])  # Body-frame (forward, left) in metres.
        if aim is None:
            raise RuntimeError('roughing_mark_missing')
        if source == ring:
            # Reacquire the piece after re-docking. The original drop point is
            # neither a current camera observation nor a guarantee it stayed put.
            if self.take_site is not None:
                piece = site.cap if site.colour == colour else None
            else:
                piece = self.observe_piece(ring[1], colour)
            if piece is None:
                raise RuntimeError('roughing_piece_missing')
            forward, left = piece
            if not (forward-aim[0])**2 + (left-aim[1])**2 <= .010**2:
                raise RuntimeError('roughing_piece_outside_ring')
            aim = piece
        return transfer(arm, source, target, colour, pickup=aim if source == ring else None,
                        drop=aim if target == ring else None)


def transfer(arm, source, target, colour, *, pickup=None, drop=None):
    previous = arm.now_ms()

    def wait(phase, ready, *, held=False, timeout_ms=2400):
        nonlocal previous
        consecutive = 0
        for _ in range(timeout_ms // 4):
            sample = arm.sample()
            if sample is None or sample.ms != previous + 4:
                raise RuntimeError(f'{phase}_feedback_gap')
            previous = sample.ms
            if sample.colour != colour or (held and sample.jaws != 2):
                raise RuntimeError(f'{phase}_grip_lost')
            consecutive = consecutive + 1 if ready(sample) else 0
            if consecutive == 5:
                return
        raise RuntimeError(f'{phase}_unconfirmed')

    try:
        arm.close(source, pickup)
        wait('grasp', lambda s: s.jaws == 2 and s.seated(source))
        arm.lift()
        wait('lift', lambda s: s.support is None and s.rise_mm >= 35., held=True)
        arm.approach(target, drop)
        wait('travel', lambda s: s.aligned and s.support is None, held=True, timeout_ms=8000)
        arm.lower()
        wait('support', lambda s: s.aligned and s.seated(target), held=True)
        arm.open()
        wait('release', lambda s: s.jaws == 0 and s.seated(target))
        result = arm.observe_landing()
        radius, height, tilt = {'ring': (10., 1., 2.), 'staging': (10., 1., 2.),
                                'stack': (10., 1.5, 3.), 'tray': (.5, .9, 4.)}[target[0]]
        if not (result and previous < result.ms <= arm.now_ms()
                and result.site == target and result.colour == colour
                and 0 <= result.radial_mm <= radius and abs(result.height_mm) <= height
                and abs(result.tilt_deg) <= tilt):
            raise RuntimeError(f'{target[0]}_landing_unconfirmed')
        return True
    except Exception:
        arm.hold()
        raise
