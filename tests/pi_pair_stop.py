"""Adjacent roughing sites at one stop, only in the early-braking memory bench."""
import math
from pathlib import Path
import tempfile

from raspberry_pi.kinematics import waypoint_command
from raspberry_pi.mission_runtime import MissionNavigationError
from raspberry_pi.task_plan import competition_task
from simulation.webots.mecanum.lx01_gcs_pace import validated_loaded_yaw_limits
from simulation.webots.mecanum.lx01_gcs_servo import yaw_duration_ms
from simulation.webots.mecanum.lx01_pick import PIVOT, RAIL, SEATS, TCP_ABOVE_CENTER, ik, swing_radius
from tests.pi_sprint_bench import EarlyBrakeBench, EarlyBrakeNavigator, _matrix
from tests.pi_wrist_bench import _STEP, mark_joints
from tests.pi_wrist_phases import mission

HOME = _STEP['home_tcp_body_m']
TRAY = (-.111694297, 0.)
# Bound every seat angle, with the same 65 mm TCP exclusion as Cargo.clear_tray_sweep.
EXCLUSION = max(math.hypot(*seat) for seat in SEATS) + .065
OUTER = .045


def loaded_turn_ms(left):
    """One hypothetical loaded outer turn from zero yaw; 20 ms quintic commands."""
    angle = abs(ik(-.245, left, .190, HOME, _STEP['lift_limits_m'])['arm_yaw'])
    rate, accel = validated_loaded_yaw_limits(swing_radius(HOME, OUTER))
    duration = max(yaw_duration_ms(angle)/1400, 1.875*angle/rate,
                   math.sqrt(10/math.sqrt(3)*angle/accel))
    return 20*math.ceil(duration/.020)


def radial_distance(yaw, reach):
    """Exact minimum distance from tray axis along a fixed-yaw radial stroke."""
    c, s = math.cos(yaw), math.sin(yaw)
    dx, dy = TRAY[0]-PIVOT[0], TRAY[1]-PIVOT[1]
    x, y = c*dx+s*dy+PIVOT[0]-HOME[0], c*dy-s*dx+PIVOT[1]-HOME[1]
    a, b = RAIL
    nearest = (a*x+b*y)/(a*a+b*b)
    t = min(max(reach, OUTER), max(min(reach, OUTER), nearest))
    return math.hypot(x-a*t, y-b*t)


def side_clearance(point, left):
    """Added paths only. Extend at yaw zero, rotate outside, then approach radially.

    Return via the same outer radius between poses. Vertical motion leaves XY
    unchanged. No claim about the existing tray entry, links or 3D collision.
    """
    if not all(map(math.isfinite, (*point, left))):
        return None
    try:
        views = [mark_joints(index, left) for index in (0, 1)]
        goals = [ik(*point, z, HOME, _STEP['lift_limits_m'])
                 for z in (.030+TCP_ABOVE_CENTER-.004, .190)]
    except (ValueError, RuntimeError):
        return None
    arc = swing_radius(HOME, OUTER)-math.dist(PIVOT, TRAY)
    nearest = min(arc, radial_distance(0., -.070),
                  *(radial_distance(q['arm_yaw'], q['arm_reach']) for q in views+goals))
    margin = nearest-EXCLUSION
    return margin if margin > 0 else None


def plan_pass(points, rings):
    """Pair consecutive work only, within a single placement or recovery pass."""
    stops = list(rings)
    for i, (a, b) in enumerate(zip(rings, rings[1:])):
        x, y = points[a-1]
        u, v = points[b-1]
        # Heading +pi/2: body left is -world X. Keep second site centred.
        if abs(a-b) == 1 and abs(u-x+.150) < 1e-6 and y == v == -1.125:
            if side_clearance((y+.88, u-x), u-x) is not None:
                stops[i] = b
                break
    return list(zip(rings, stops))


class PairNavigator(EarlyBrakeNavigator):
    reuse = None
    side = 0.

    def dock(self, station, ring):
        if station != 'roughing':
            self.reuse = None
            return super().dock(station, ring)
        if not self.plan or self.plan[0][0] != ring:
            raise MissionNavigationError('roughing_order_changed')
        _, stop = self.plan.pop(0)
        reuse, self.reuse = self.reuse == ring, None
        if stop == ring and not reuse:
            return super().dock(station, ring)

        points = self.layout.roughing_placements
        x, y = points[ring-1]
        target = (points[stop-1][0], -.88, math.pi/2)
        if not reuse:
            self._approach(target)
        elif not waypoint_command(self.tracker.pose, target)[1]:
            return super().dock(station, ring)
        self.side = target[0]-x
        try:
            obs = self.observe_mark(station, ring)
        finally:
            self.side = 0.
        if obs is None:
            # Only the extra view may fall back. No mechanism call has begun.
            if not reuse:
                return super().dock(station, ring)
            raise MissionNavigationError(f'work_mark_missing:{station}:{ring}')
        f, left, yaw = obs
        c, s = math.cos(yaw), math.sin(yaw)
        pose = (x-c*f+s*left, y-s*f-c*left, yaw)
        if not waypoint_command(pose, target)[1]:
            raise MissionNavigationError(f'work_pose_unconfirmed:{station}:{ring}')
        if not reuse:
            self.reuse = stop
        self.shared.append(dict(ring=ring, stop=stop, reused=reuse))
        return pose


class PairBench(EarlyBrakeBench):
    navigation_model = PairNavigator

    def __init__(self, *, charge_turn=False):
        super().__init__()
        self.label += '-paired-turn' if charge_turn else '-paired'
        self.charge_turn = charge_turn
        if charge_turn:
            # Sensitivity only. Do not change shared history or shorten any action.
            self.inventory.durations = [list(row) for row in self.inventory.durations]
        self.rejected = []

    def navigator_type(self, *args, **kwargs):
        nav = super().navigator_type(*args, **kwargs)
        nav.plan, nav.shared = [], []
        for rings in competition_task(self.code)['roughing_slots']:
            nav.plan.extend(plan_pass(self.layout.roughing_placements, rings)*2)
        return nav

    def parking_goal(self, station, point):
        if station == 'roughing':
            return point[0]+self.view_left, -.88, math.pi/2
        return super().parking_goal(station, point)

    def observe_mark(self, station, ring):
        self.view_left = self.nav.side
        visit = self.parked() if self.view_left else None
        try:
            obs = super().observe_mark(station, ring)
            if not self.view_left:
                return obs
            if visit is None or self.parked() != visit:
                raise MissionNavigationError('side_stop_lost')
            record = self.records[-1]
            if obs is not None:
                site = self.rows[station].site
                margin = side_clearance(site.cap or site.ground, self.view_left)
                if margin is not None:
                    record['side_margin_mm'] = margin*1000
                    if self.charge_turn:
                        extra = loaded_turn_ms(self.view_left)-loaded_turn_ms(0.)
                        phase, index = divmod(len(self.inventory.completed_ms), 3)
                        self.inventory.durations[phase][index] += extra
                        record['extra_turn_ms'] = extra
                    return obs
                self.rows[station].take_site(ring)  # Discard the unapproved observation.
                record['reason'] = 'side_clearance'
            # Only a failed pre-grip inspection can return to the normal approach.
            if self.anchor != (station, len(self.arrivals)) or self.inventory.arm.held is not None:
                raise MissionNavigationError('side_fallback_unconfirmed')
            # Keep failed exposures and elapsed time separate from the 24 work events.
            self.rejected.append(dict(record=self.records.pop(), dock=self.docks.pop(),
                                      exposure_ms=self.observations.pop()))
            return None
        finally:
            self.view_left = 0.

    def metrics(self):
        result = super().metrics()
        result.update(shared_stops=self.nav.shared, rejected=self.rejected, views=self.views)
        budget = result['budget_ms']
        if budget:
            lost = sum(r['exposure_ms'] for r in self.rejected)
            budget['navigation'] -= lost
            budget['observation'] += lost
            result['checks'] &= not self.nav.plan
        return result


def replay(baseline, *, charge_turn=False):
    scenarios = _matrix([baseline], 120, 6, early=True)
    out = Path(tempfile.mkdtemp(prefix='pi-pair-stop-', dir='logs'))
    print(out, flush=True)
    for key, row in sorted(scenarios.items()):
        code, offset, traction, period, direction, route = key
        if not row['valid'] or route != 'centre' or 'shared_stops' in row['experiment']:
            raise ValueError('expected valid individual stops on centre route')
        mission(out, code, offset, (8, 8), traction=traction, period=period,
                direction=direction, bench=PairBench(charge_turn=charge_turn))
    return out
