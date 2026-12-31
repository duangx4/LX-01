"""Counterfactual, memory-only cruise. No live transport or firmware changes."""
from collections import deque
from functools import partial
import math
from pathlib import Path
import tempfile

from raspberry_pi.arena_navigation import ArenaNavigator
from raspberry_pi.drive import DriveLink, WheelGuard
from raspberry_pi.kinematics import waypoint_command
from raspberry_pi.planner import Planner, angle_delta
from raspberry_pi.vision import detect_blocks
from raspberry_pi.wheel_feedback import _bounded_increment
from simulation.webots.arena.layout import Obstacle, assert_obstacles_legal
from tests.pi_motion_bench import PARAMS
from tests.pi_wrist_bench import WristBench
from tests.pi_wrist_phases import mission
from tests.test_pi_logged_e2e import FIRST, SECOND


RIM_PER_RPM = math.tau * PARAMS['wheel_radius_m'] / 60
SPEEDS = (20, 45, 60, 80)
CASES = [(offset, .996) for offset in (2.3, 1, 7, 13, 19)] + [(2.3, .99)]
HOLDOUT = [(offset, traction) for offset in (3.7, 9.4, 15.6) for traction in (.996, .99)]


def required_clearance(rpm):
    """Straight-line model only: 160 ms delay, worst ramp phase, 10 mm spare."""
    if type(rpm) is not int or not 20 <= rpm <= 100:
        raise ValueError('invalid simulated rpm')
    # Include a full tick at peak, then one tick per lower integer speed.
    return .010 + RIM_PER_RPM * (.160*rpm + .020*rpm*(rpm+1)/2)


def allowed_profile(clear_m):
    """Pre-run sizing for assumed unobstructed distance, not a live obstacle sensor."""
    if type(clear_m) not in (float, int) or not math.isfinite(clear_m) or clear_m <= 0:
        return None
    return max((r for r in SPEEDS if required_clearance(r) <= clear_m), default=None)


def approach_limit(distance, rpm):
    # Reserve 120 ms for feedback, refresh and the ramp tick. Keep the original
    # proportional approach below 79 mm/s; above it allow less than 1 RPM/20 ms.
    a = .16
    lag = .12
    braking = math.sqrt((a*lag)**2 + 2*a*distance) - a*lag
    return min(rpm*RIM_PER_RPM, max(.079, braking))


class CruiseNavigator(ArenaNavigator):
    cruising = False
    cruise_rpm = 20
    soft_stop = False
    transit = False
    extended = False
    segment_kind = 'slow'
    turn_limit = .8
    braking = .175

    def go_to(self, station):
        self.transit = True
        try:
            super().go_to(station)
        finally:
            self.transit = False

    def _drive_segment(self, target, duration_s, *, via=()):
        start = self.tracker.pose
        distance = math.dist(start[:2], target[:2])
        angle = abs(angle_delta(start[2], target[2]))
        # Select once, before opening the memory link. Do not accelerate a
        # parked correction, compound path or arbitrary short detour.
        if self.transit and distance > .45 and angle < .01:
            self.segment_kind = 'transfer'
        elif self.extended and not self.transit and .12 <= distance <= .32 and angle < .01:
            self.segment_kind = 'ring'
        elif self.extended and self.transit and distance < .06 and 1.3 <= angle <= 1.6:
            self.segment_kind = 'turn'
        self.cruising = self.cruise_rpm > 20 and not via and self.segment_kind != 'slow'
        try:
            super()._drive_segment(target, duration_s, via=via)
        finally:
            self.cruising = False
            self.segment_kind = 'slow'

    def _waypoint_command(self, pose, target):
        distance = math.dist(pose[:2], target[:2])
        if self.extended:
            # Tighten slow scan approaches: the 1% slip case can accumulate
            # 18 mm on the southbound run before the independent 20 mm gate.
            velocity, reached = waypoint_command(
                pose, target, position_tolerance=.001 if self.transit and not self.cruising else .0025,
                yaw_tolerance=.005, gain=5., linear_limit=self.cruise_rpm*RIM_PER_RPM if self.cruising else .12,
                yaw_limit=self.turn_limit if self.cruising and self.segment_kind == 'turn' else .5)
        elif self.cruising:
            velocity, reached = waypoint_command(
                pose, target, position_tolerance=.0025, yaw_tolerance=.005,
                gain=self.gain, linear_limit=approach_limit(distance, self.cruise_rpm), yaw_limit=.5)
        else:
            velocity, reached = super()._waypoint_command(pose, target)
        if reached or not self.soft_stop:
            return velocity, reached
        # Scale all axes together. The drive ramps the largest wheel by only
        # one RPM per tick, even for a combined translation and turn.
        k = (PARAMS['wheelbase_m'] + PARAMS['track_m']) / 2
        remaining = distance + k*abs(angle_delta(pose[2], target[2]))
        demand = abs(velocity[0]) + abs(velocity[1]) + k*abs(velocity[2])
        a, lag = (.175, .12) if self.extended else (.145, .16)
        if self.extended and self.cruising:
            a = self.braking
        bound = math.sqrt((a*lag)**2 + 2*a*remaining) - a*lag
        scale = min(1., bound/demand)
        return tuple(v*scale for v in velocity), False


class _MemoryLink(DriveLink):
    def __init__(self, bench):
        if not isinstance(bench, CruiseBench):
            raise TypeError('memory bench required')
        super().__init__(bench, clock=bench.clock, sleep=bench.sleep)

    def _guard_type(self, now_ms, on_increment):
        guard = WheelGuard(now_ms, on_increment)
        if self.stream.active_rpm > 20:
            guard._increment = partial(_bounded_increment, rpm_bound=self.stream.active_rpm + 10)
        return guard


class ObservedWindow:
    """A test-only lower dwell bound, not a prediction from the simulated clock."""
    def __init__(self, minimum_dwell_ms):
        if minimum_dwell_ms is not None and (
                type(minimum_dwell_ms) is not int or not 0 <= minimum_dwell_ms <= 11500):
            raise ValueError('invalid minimum dwell')
        self.minimum_dwell_ms = minimum_dwell_ms
        self.previous = self.step = self.motion_ms = None
        self.authorizations = []

    def observe(self, ms, view, colour, point):
        if point is None or view is None:
            self.previous = self.step = None
            return
        step = None
        if self.previous is not None:
            t, old_view, old_colour, old_point = self.previous
            if (old_view == view and old_colour == colour and 0 < ms-t <= 160
                    and .002 <= math.dist(point, old_point) <= .040):
                step = tuple((p-q)/(ms-t) for p, q in zip(point, old_point))
                if self.step is not None:
                    # Reject an isolated jump, reversal or large speed change.
                    a, b = math.hypot(*self.step), math.hypot(*step)
                    dot = sum(u*v for u, v in zip(self.step, step))
                    if .5 <= a/b <= 2 and dot >= .9*a*b:
                        self.motion_ms = t  # Earlier edge of last measured interval.
        self.step = step
        self.previous = ms, view, colour, point

    def _has_time(self, ms, reserve):
        return (self.minimum_dwell_ms is not None and self.motion_ms is not None
                and 0 <= ms-self.motion_ms < self.minimum_dwell_ms-reserve)

    def can_aim(self, ms):
        return self._has_time(ms, 1600)

    def can_close(self, ms):
        if not self._has_time(ms, 400):
            return False
        self.authorizations.append((self.motion_ms, ms))
        return True


class SharedWindow(ObservedWindow):
    """Only the motion timestamp can be shared. Never substitute a pickup point."""

    track_when_visible = False

    def __init__(self, disc, minimum_dwell_ms):
        super().__init__(minimum_dwell_ms)
        self._capture = disc.capture
        self.project = disc.project
        self.radius_px = .015/disc.scale
        self.centre = tuple(sum(axis)/len(disc.windows) for axis in zip(*disc.windows))
        self.radius = math.dist(self.centre, disc.windows[0])
        self.frames = {colour: deque(maxlen=3) for colour in (1, 2, 3)}
        self.exposure = None
        self.witnesses = []

    def capture(self, interval_ms):
        ms, (view, image) = self._capture(interval_ms)
        self.exposure = ms, view, image
        return ms, (view, image)

    def _track(self, ms, view, colour, point):
        history = self.frames[colour]
        if point is None or abs(math.dist(self.centre, point)-self.radius) > .006:
            history.clear()
            return
        if history and (view != history[-1][1] or not 0 < ms-history[-1][0] <= 160):
            history.clear()
        angle = math.atan2(point[1]-self.centre[1], point[0]-self.centre[0])
        history.append((ms, view, angle))
        if len(history) == 3:
            a, b, c = history
            # Allow for projection error around 6..10 s/rev, but reject a
            # reversal, a single jump or a stationary second interval.
            u = 1000*angle_delta(a[2], b[2])/(b[0]-a[0])
            v = 1000*angle_delta(b[2], c[2])/(c[0]-b[0])
            if (.48 <= abs(u) <= 1.18 and .48 <= abs(v) <= 1.18 and abs(u-v) <= .25
                    and (self.motion_ms is None or b[0] > self.motion_ms)):
                self.motion_ms = b[0]
                self.witnesses.append((b[0], colour, u, v))

    def observe(self, ms, view, colour, point):
        super().observe(ms, view, colour, point)
        exposure, self.exposure = self.exposure, None
        if ((point is not None and not self.track_when_visible) or view is None or exposure is None or
                exposure[:2] != (ms, view) or exposure[2] is None):
            for history in self.frames.values():
                history.clear()
            return {}
        observed = {}
        for other in self.frames:
            if other == colour:
                self.frames[other].clear()
                continue
            hits = detect_blocks(exposure[2], other, expected_cap_radius_px=self.radius_px)
            witness = self.project(*hits[0]['center_px']) if len(hits) == 1 else None
            self._track(ms, view, other, witness)
            if witness is not None:
                observed[other] = witness
        return observed


class CruiseBench(WristBench):
    memory_link = _MemoryLink
    navigation_model = CruiseNavigator

    def __init__(self, rpm, *, guarded=False, soft_stop=False, route='centre', extended=False,
                 shared=False, minimum_dwell_ms=11500):
        self.required_clear_m = required_clearance(rpm)
        if type(extended) is not bool or extended and not (guarded and soft_stop and rpm == 45):
            raise ValueError('extended cruise requires guarded soft-stop 45 RPM')
        self.extended = extended
        super().__init__()
        self.label = f'cruise-{rpm}'
        self.soft_stop = soft_stop
        if soft_stop:
            self.label += '-soft'
        if type(shared) is not bool or shared and not extended:
            raise ValueError('shared motion requires extended profile')
        if guarded:
            self.label += '-guarded'
            self.disc.pickup_window = (SharedWindow(self.disc, minimum_dwell_ms) if shared
                                       else ObservedWindow(minimum_dwell_ms))
        if extended:
            self.label += '-extended'
        if shared:
            self.label += '-shared'
            self.disc.capture = self.disc.pickup_window.capture
        self.cruise_rpm = rpm
        self.active_rpm = 20
        self.nav = None
        self.peak = self.slow_peak = self.above_20_ms = self.cap_ms = 0
        self.stops = []
        self.trace = [self.pose]
        self.segments = []
        self.observations = []
        self.scan_errors_mm = []
        self.route = route
        if route not in ('centre', 'west', 'east'):
            raise ValueError('invalid test route')
        if route != 'centre':
            self.label += '-' + route
            obstacle = Obstacle(0, 0., 0., .025, .1, 42)
            assert_obstacles_legal(self.layout, (obstacle,))
            self.layout.obstacles = (obstacle,)
            self.circles[1:] = [(obstacle.center, obstacle.radius_m)]
            if route == 'east':
                allowed = self.planner.edge_allowed
                self.planner.edge_allowed = lambda a, b: not (a[1] > .9 and b[0] < -.8) and allowed(a, b)

    def navigator_type(self, *args, **kwargs):
        self.nav = self.navigation_model(*args, **kwargs)
        self.nav.cruise_rpm = self.cruise_rpm
        self.nav.soft_stop = self.soft_stop
        self.nav.extended = self.extended
        return self.nav

    def link(self):
        self.active_rpm = self.cruise_rpm if self.nav.cruising else 20
        self.motion_params = PARAMS if self.active_rpm == 20 else dict(
            PARAMS, max_linear_m_s=self.active_rpm*RIM_PER_RPM,
            max_wheel_rad_s=self.active_rpm*math.tau/60)
        if self.active_rpm > 20 and self.nav.segment_kind == 'turn':
            self.motion_params['max_yaw_rad_s'] = self.nav.turn_limit
        self.segments.append(dict(start=self.ms, rpm=self.active_rpm, peak=0, item=len(self.docks),
                                  kind=self.nav.segment_kind if self.nav.cruising else 'slow'))
        return self.memory_link(self)

    def _stop_wheels(self):
        # Do not zero the actual wheels. Decelerate on the same 20 ms ticks.
        if any(self.target) or any(self.rpm):
            self.stops.append(dict(ms=self.ms, rpm=max(map(abs, self.rpm)), tail_mm=0.))
        self.target = (0,)*4

    def _integrate(self, turns, dt):
        before = self.pose
        super()._integrate(turns, dt)
        if not any(turns):
            return
        self.trace.append(self.pose)
        peak = max(abs(round(r)) for r in self.rpm)
        self.peak = max(self.peak, peak)
        if self.active_rpm == 20:
            self.slow_peak = max(self.slow_peak, peak)
        self.segments[-1]['peak'] = max(self.segments[-1]['peak'], peak)
        self.above_20_ms += dt * (peak > 20)
        self.cap_ms += dt * (peak == self.cruise_rpm)
        if not any(self.target) and self.stops:
            self.stops[-1]['tail_mm'] += math.dist(before[:2], self.pose[:2])*1000

    def observe_mark(self, station, ring):
        start = self.ms
        result = super().observe_mark(station, ring)
        self.observations.append(self.ms-start)
        return result

    def localize(self, station, prior):
        measured = super().localize(station, prior)
        self.scan_errors_mm.append(1000*math.dist(measured[:2], self.nav.stations[station][:2]))
        return measured

    def check_sweep(self):
        audit = Planner(self.layout, PARAMS)
        return all(audit.edge_allowed(a, b) for a, b in zip(self.trace, self.trace[1:]))

    def metrics(self):
        completed = self.inventory.completed_ms
        checks = (self.peak <= self.cruise_rpm and self.slow_peak <= 20 and
                  self.scans == 36 and len(self.arrivals) == 6 and len(self.docks) == 24 and
                  all(d[3] <= .005 and d[4] <= .010 for d in self.docks) and
                  all(s['peak'] <= s['rpm'] for s in self.segments))
        budget = None
        if len(completed) == len(self.observations) == len(self.docks) == 24:
            nav = [d[2]-obs-prior for d, obs, prior in zip(self.docks, self.observations, [0]+completed)]
            waits = sum(self.disc.waits)
            handling = sum(map(sum, self.inventory.durations))
            budget = dict(transfers=sum(nav[i] for i in (3, 9, 12, 15, 21)),
                          navigation=sum(nav), observation=sum(self.observations), raw=waits, handling=handling)
            checks = checks and min(nav) >= 0 and sum(nav)+sum(self.observations)+waits+handling == self.ms
        crossings = []
        for index, arrival in ((2, 1), (14, 4)):
            if len(completed) > index and len(self.arrivals) > arrival:
                xs = [x for ms, _, (x, y, _) in self.commands
                      if completed[index] < ms < self.arrivals[arrival][1] and abs(y) < .015]
                crossings.append(bool(xs) and all(abs(x) < .025 if self.route == 'centre'
                                                  else x < -.81 if self.route == 'west' else x > .81 for x in xs))
        checks = checks and crossings == [True, True]
        window = getattr(self.disc, 'pickup_window', None)
        close_checks = []
        if window is not None:
            # Independent judge only. The controller never receives phase or angle.
            commands = self.inventory.arm.commands
            for i, (op, ms) in enumerate(commands):
                if op == 'close' and i and commands[i-1][0] == 'aim' and i+1 < len(commands):
                    next_op, end = commands[i+1]
                    angle = self.disc.motion.angle
                    still = next_op == 'lift' and end > ms and angle(ms/1000) == angle(end/1000)
                    close_checks.append((ms, end, still))
            checks = (checks and len(close_checks) == 6 and all(c[2] for c in close_checks)
                      and [c[0] for c in close_checks] == [ms for _, ms in window.authorizations])
        return dict(checks=checks, budget_ms=budget, cruise_rpm=self.cruise_rpm, soft_stop=self.soft_stop,
                    route=self.route, crossings=crossings, extended=self.extended,
                    witnesses=getattr(window, 'witnesses', None),
                    minimum_dwell_ms=window.minimum_dwell_ms if window else None,
                    scan_errors_mm=self.scan_errors_mm,
                    required_clear_m=self.required_clear_m,
                    raw_close_checks=close_checks,
                    authorizations=window.authorizations if window else None,
                    peak_rpm=self.peak, slow_peak_rpm=self.slow_peak,
                    above_20_ms=self.above_20_ms, cap_ms=self.cap_ms, trace_points=len(self.trace),
                    segments=self.segments, stops=self.stops)


def compare(speeds, cases=CASES, codes=(FIRST, SECOND), *, guarded=False, soft_stop=False,
            motions=((8., 1),), routes=('centre',), extended=False, shared=False):
    out = Path(tempfile.mkdtemp(prefix='pi-cruise-', dir='logs'))
    print(out, flush=True)
    results = [mission(out, code, offset, (8, 8), traction=traction, period=period, direction=direction,
                       bench=CruiseBench(rpm, guarded=guarded, soft_stop=soft_stop,
                                         route=route, extended=extended, shared=shared))
               for route in routes for period, direction in motions for offset, traction in cases
               for code in codes for rpm in speeds]
    if not all(results):
        raise RuntimeError('incomplete_cruise_sweep')


if __name__ == '__main__':
    compare((20, 30, 45, 60, 80), cases=CASES[:1], codes=(SECOND,))
