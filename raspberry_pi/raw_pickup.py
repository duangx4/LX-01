"""Stationary side-dock pickup from timestamped wrist exposures."""
import math

from .roughing import transfer
from .vision import detect_blocks


class RawPickup:
    def __init__(self, arm, capture, project, cap_radius_px, windows, reachable, *,
                 next_view=None, wrist_pose=None, switch_after=(4, 4), pickup_window=None):
        if (not isinstance(switch_after, tuple) or len(switch_after) != 2
                or any(type(n) is not int or n < 1 for n in switch_after)):
            raise ValueError('invalid_raw_switch_after')
        self.switch_after = switch_after
        self.arm = arm
        self.capture = capture
        self.project = project
        self.cap_radius_px = cap_radius_px
        self.windows = windows
        self.reachable = reachable
        self.next_view = next_view
        self.wrist_pose = wrist_pose
        self.pickup_window = pickup_window

    def _target(self, colour, previous, interval):
        ms, image = self.capture(interval)
        if type(ms) is not int or not (previous < ms <= self.arm.now_ms() < ms + 160):
            raise RuntimeError('raw_frame_stale')
        view = None
        if self.wrist_pose is not None:
            if not isinstance(image, tuple) or len(image) != 2:
                raise RuntimeError('raw_exposure_pose')
            view, image = image
            if view is None or view != self.wrist_pose():
                raise RuntimeError('raw_exposure_pose')
        point = None
        if image is not None:
            hits = detect_blocks(image, colour, expected_cap_radius_px=self.cap_radius_px)
            if len(hits) == 1:
                point = self.project(*hits[0]['center_px'])
        if self.pickup_window is not None:
            self.pickup_window.observe(ms, view, colour, point)
        if point is not None and any(math.dist(point, xy) < .022 for xy in self.windows) and self.reachable(point):
            if self.arm.now_ms() - ms >= 160:
                raise RuntimeError('raw_frame_stale')
            if self.wrist_pose is not None and view != self.wrist_pose():
                raise RuntimeError('raw_exposure_pose')
            return ms, point, view
        return ms, None, view

    def load_raw(self, tray, colour):
        start = previous = self.arm.now_ms()
        deadline = start + 50000
        quiet = []
        misses = 0
        last_view = None
        # Check the other side once, then allow a longer search between turns.
        limit, repeat = self.switch_after
        while self.arm.now_ms() < deadline:
            # The wrist produces an exposure every 80 ms. Take the first one
            # immediately available, then process alternate frames to limit CPU.
            ms, point, view = self._target(colour, previous, 80 if previous == start else 160)
            if self.arm.now_ms() >= deadline:
                break
            if ms - previous > 160 or view != last_view:
                quiet.clear()
            last_view = view
            previous = ms
            if point is None:
                quiet.clear()
                misses += 1
                if misses >= limit and self.next_view is not None:
                    if self.next_view() is not True or (view is not None and self.wrist_pose() == view):
                        raise RuntimeError('raw_view_unconfirmed')
                    previous = self.arm.now_ms()
                    limit = repeat
                    misses = 0
                continue
            misses = 0
            if quiet and (math.dist(point, quiet[-1][1]) >= .00045
                          or any(math.dist(point, p) > .0008 for _, p in quiet)):
                quiet.clear()
            quiet.append((ms, point))
            if ms - quiet[0][0] < 640:
                continue
            if self.pickup_window is not None and self.pickup_window.can_aim(self.arm.now_ms()) is not True:
                continue
            # Stay above the carrier while aiming. No contact attempt until a
            # fresh frame at the end of the approach confirms the same target.
            try:
                self.arm.preposition(point)
                previous, fresh, aimed = self._target(colour, self.arm.now_ms(), 80)
                if view is not None and aimed == view:
                    raise RuntimeError('raw_aim_unconfirmed')
            except Exception:
                self.arm.hold()
                raise
            if self.arm.now_ms() >= deadline:
                self.arm.hold()
                break
            if fresh is None or math.dist(point, fresh) >= .00045:
                quiet.clear()
                continue
            if self.pickup_window is not None and self.pickup_window.can_close(self.arm.now_ms()) is not True:
                quiet.clear()
                continue
            return transfer(self.arm, ('raw', 0), ('tray', tray), colour, pickup=point)
        raise RuntimeError('raw_stationary_target_timeout')
