"""Memory-only faster wheel ramps. Keep the existing bridge motion bounds."""
import math
from pathlib import Path
import tempfile

from raspberry_pi.kinematics import forward
from raspberry_pi.wheel_feedback import FORWARD_SIGNS, GEOMETRY
from tests.pi_cruise_bench import CruiseBench, CruiseNavigator, RIM_PER_RPM, _MemoryLink
from tests.pi_cruise_report import runs
from tests.pi_wrist_phases import mission


def straight_bounds(rpm, step, distance=1.7955):
    """Ideal rest-to-rest time, delayed halt clearance with a 10 mm reserve."""
    if (type(rpm) is not int or not 1 <= rpm <= 250 or type(step) is not int
            or not 1 <= step <= 10 or not math.isfinite(distance) or distance <= 0):
        raise ValueError('invalid ramp')
    accel = step * RIM_PER_RPM / .020
    peak = min(rpm * RIM_PER_RPM, math.sqrt(distance * accel))
    duration = distance / peak + peak / accel
    # 160 ms at peak plus a worst-phase full tick before the first decrement.
    clearance = .010 + RIM_PER_RPM * (.160*rpm + .020*sum(range(rpm, 0, -step)))
    return duration, clearance


def align_counts(previous, current):
    """Interpolate encoder counts to the oldest slot, never extrapolate."""
    age = max(current.ages_ms)
    dt = (current.time_ms - previous.time_ms) % 2**32
    counts = []
    for a, b, t, u in zip(previous.counts, current.counts, previous.ages_ms, current.ages_ms):
        if not 0 <= age-u < dt+t-u:
            raise OSError('unbracketed wheel sample')
        counts.append(b - (b-a)*(age-u)/(dt+t-u))
    return tuple(counts)


class AlignedLink(_MemoryLink):
    def _guard_type(self, now_ms, on_increment):
        guard = super()._guard_type(now_ms, on_increment)
        if self.stream.nav.segment_kind != 'turn':
            return guard
        check = guard._increment
        last = None

        def increment(previous, current, now):
            nonlocal last
            if check(previous, current, now) is None:
                return None
            # The two startup reports precede any velocity command.
            start = previous.counts if last is None else last
            last = align_counts(previous, current)
            turns = [(b-a)*s*math.tau/65536 for a, b, s in zip(start, last, FORWARD_SIGNS)]
            return forward(turns, GEOMETRY)

        guard._increment = increment
        return guard


class SprintBench(CruiseBench):
    memory_link = AlignedLink

    def __init__(self, rpm=120, step=6, *, route='centre'):
        if type(rpm) is not int or rpm not in (80, 100, 120) or type(step) is not int or step not in (4, 6, 8):
            raise ValueError('unsupported memory profile')
        super().__init__(45, guarded=True, soft_stop=True, extended=True, shared=True, route=route)
        self.label = f'sprint-{rpm}-{step}-{route}'
        self.cruise_rpm = rpm
        self.step = step
        self.required_clear_m = straight_bounds(rpm, step)[1]

    def navigator_type(self, *args, **kwargs):
        nav = super().navigator_type(*args, **kwargs)
        nav.turn_limit = 1.9
        nav.braking = .175 * self.step
        return nav

    def link(self):
        self.rpm_per_tick = self.step if self.nav.cruising else 1
        link = super().link()
        self.segments[-1]['rpm_per_tick'] = self.rpm_per_tick
        return link

    def metrics(self):
        result = super().metrics()
        result.update(rpm_per_tick=self.step, turn_limit=self.nav.turn_limit)
        return result


class EarlyBrakeNavigator(CruiseNavigator):
    zone_m = .40

    def _drive_segment(self, target, duration_s, *, via=()):
        self.goal = target
        super()._drive_segment(target, duration_s, via=via)

    def _waypoint_command(self, pose, target):
        velocity, reached = super()._waypoint_command(pose, target)
        if reached or not self.cruising:
            return velocity, reached
        # Assume long transfers have a known reduced-clearance final zone.
        # Account for feedback and command lag before reaching the zone.
        cap = 80 * RIM_PER_RPM
        if self.segment_kind == 'transfer':
            ahead = max(0., math.dist(pose[:2], target[:2]) - self.zone_m)
            lag = self.braking * .12
            cap = max(cap, math.sqrt(lag**2 + cap**2 + 2*self.braking*ahead) - lag)
        k = (GEOMETRY['wheelbase_m'] + GEOMETRY['track_m'])/2
        demand = abs(velocity[0]) + abs(velocity[1]) + k*abs(velocity[2])
        if demand <= cap:
            return velocity, False
        return tuple(v*cap/demand for v in velocity), False


class EarlyBrakeBench(SprintBench):
    navigation_model = EarlyBrakeNavigator

    def __init__(self, *, route='centre'):
        super().__init__(120, 6, route=route)
        self.label += '-early'

    def _integrate(self, turns, dt):
        super()._integrate(turns, dt)
        # Independent plant audit only. No ground-truth feedback to navigation.
        if not any(turns):
            return
        segment = self.segments[-1]
        if segment['kind'] != 'transfer' or math.dist(self.pose[:2], self.nav.goal[:2]) <= self.nav.zone_m:
            segment['zone_peak'] = max(segment.get('zone_peak', 0), *map(abs, self.rpm))

    def metrics(self):
        result = super().metrics()
        result.update(zone_m=self.nav.zone_m, zone_rpm=80)
        result['checks'] &= all(s.get('zone_peak', 0) <= 80.000001 for s in self.segments)
        return result


def _matrix(directories, rpm, step, early=False):
    scenarios = {}
    for directory in directories:
        for key, speed, row in runs(directory):
            exp = row['experiment']
            if (key in scenarios or speed != rpm or not exp['extended']
                    or exp['witnesses'] is None or exp.get('rpm_per_tick', 1) != step
                    or step != 1 and exp['turn_limit'] != 1.9
                    or (exp.get('zone_m'), exp.get('zone_rpm')) != ((.40, 80) if early else (None, None))):
                raise ValueError('duplicate or mismatched profile')
            if row['valid']:
                budget = exp['budget_ms']
                if (budget['handling'], budget['observation'], budget['raw']) != (
                        94880, 8640, sum(row['waits'])):
                    raise ValueError('changed timing assumptions')
                for s in exp['segments']:
                    expected = (20, 1) if s['kind'] == 'slow' else (rpm, step)
                    if (s['rpm'], s.get('rpm_per_tick', 1)) != expected or s['peak'] > s['rpm']:
                        raise ValueError('segment mismatch')
            elif step == 1:
                raise ValueError('incomplete baseline')
            scenarios[key] = row
    if not scenarios:
        raise ValueError('empty matrix')
    return scenarios


def pairs(baselines, candidate, rpm, step, expected, *, early=False):
    base = _matrix(baselines, 45, 1)
    trial = _matrix([candidate], rpm, step, early)
    if base.keys() != trial.keys() or len(base) != expected:
        raise ValueError('incomplete comparison')
    return [(base[key], trial[key]) for key in sorted(base)]


def replay(baselines, rpm=120, step=6, *, early=False):
    if early and (rpm, step) != (120, 6):
        raise ValueError('early braking requires 120 RPM and six RPM per tick')
    scenarios = _matrix(baselines, 45, 1)
    out = Path(tempfile.mkdtemp(prefix='pi-sprint-', dir='logs'))
    print(out, flush=True)
    for code, offset, traction, period, direction, route in sorted(scenarios):
        mission(out, code, offset, (8, 8), traction=traction, period=period, direction=direction,
                bench=EarlyBrakeBench(route=route) if early else SprintBench(rpm, step, route=route))
    return out
