"""Offline Rev2 command timing. No controller, simulator process or hardware."""
from collections import Counter
from dataclasses import dataclass
from itertools import groupby
import json
import math
from pathlib import Path

from simulation.webots.mecanum.lx01_gcs_pace import (
    LOADED_REACH_ACCELERATION, validated_loaded_yaw_limits, world_motor_limits)
from simulation.webots.mecanum.lx01_gcs_servo import yaw_duration_ms
from simulation.webots.mecanum.lx01_pick import PIVOT, RAIL, SEATS, ik, swing_radius
from tests.pi_pair_stop import HOME, TRAY, EXCLUSION, PairBench, PairNavigator, radial_distance
from tests.pi_wrist_bench import _STEP, mark_joints

RUN = Path('logs/webots-lx01/20261209-112902-a4825f7e')
REPORT = Path('logs/lx01-replay/seed42/e246ee0caf7483f1096a4a29c78d4cd7911cbd6f8d04ccb10ca7d6756bd1f4a4.json')
AXES = ('arm_yaw', 'arm_reach', 'arm_lift')
LIMITS = world_motor_limits()


@dataclass(frozen=True)
class Pace:
    speed: float
    acceleration: float

    def __post_init__(self):
        if not all(math.isfinite(x) and x > 0 for x in (self.speed, self.acceleration)):
            raise ValueError('invalid historical pace')


def command_ms(start, goal, pace, *, loaded):
    """Quintic move from rest. Return command time, excluding servo settling."""
    if len(start) != len(goal) or len(start) not in (2, 3):
        raise ValueError('expected yaw, reach and optionally lift')
    for q in (start, goal):
        if (not all(map(math.isfinite, q)) or abs(q[0]) > math.pi or not -.12 <= q[1] <= .055
                or len(q) == 3 and not _STEP['lift_limits_m'][0] <= q[2] <= 0):
            raise ValueError('invalid joint goal')
    duration = 0.
    for i, (a, b) in enumerate(zip(start, goal)):
        delta = abs(b-a)
        if delta < (.001 if i == 0 else .00006):
            continue
        if i == 0:
            duration = max(duration, yaw_duration_ms(delta)/1400)
            if not loaded:
                continue
            rate, accel = validated_loaded_yaw_limits(swing_radius(HOME, max(start[1], goal[1])))
            rate *= pace.speed
            accel *= pace.acceleration
        else:
            axis = ('reach', 'lift')[i-1]
            rate, accel = LIMITS[axis+'MaxRate'], .8*LIMITS[axis+'Acceleration']
            if loaded:
                accel = min(accel, LOADED_REACH_ACCELERATION if i == 1 else 1.)
        duration = max(duration, 1.875*delta/rate, math.sqrt(10/math.sqrt(3)*delta/accel))
    return 20*math.ceil(duration/.020)


def ms(t):
    value = round(1000*t)
    if abs(1000*t-value) > 1e-5 or value % 4:
        raise ValueError('invalid 4 ms timestamp')
    return value


def phases(path):
    """Use the last sample before each phase, never the first sample after the move."""
    previous = None
    tick = 0
    with path.open(encoding='utf8') as stream:
        for name, rows in groupby(map(json.loads, stream), key=lambda row: row['phase']):
            start, initial = tick, previous
            for row in rows:
                tick += 4
                if ms(row['t']) != tick:
                    raise ValueError('trace sample gap')
                previous = row['q']
            yield name, start, tick, initial, previous


def read_json(path):
    return json.loads(path.read_text(encoding='utf8'))


def audit(run=RUN, report=REPORT):
    meta = read_json(run/'run_meta.json')
    ledger = read_json(report)['report']
    handoffs = read_json(run/'mission_audit.json')
    events = ledger['events']
    if (not handoffs['ok'] or meta['status'] != 'passed' or not meta['revised_step']
            or meta['gcs_pace']['world_motor_limits'] != LIMITS
            or meta['run_id'] != ledger['run_id'] or ledger['task'] != handoffs['task']
            or len(events) != 24 or len(handoffs['handoffs']) != 24):
        raise ValueError('archive mismatch')
    scales = meta['pace_scales']
    pace = Pace(float(scales['LX01_LOADED_RATE_SCALE']), float(scales['LX01_LOADED_ACCEL_SCALE']))
    commands = {}
    with (run/'mobile_actuators.jsonl').open(encoding='utf8') as stream:
        for row in map(json.loads, stream):
            if row['method'] == 'setPosition' and row['device'] in AXES:
                commands.setdefault(ms(row['time_s']), {})[row['device']] = row['value']
    spans = list(phases(run/'mobile_trace.jsonl'))
    totals = Counter()
    actions = []
    for index, (event, custody) in enumerate(zip(events, handoffs['handoffs'])):
        t, opened, end = (ms(event[k]) for k in ('close_s', 'open_s', 'verified_s'))
        if (event['missing'] or not t < opened < end or t != ms(custody['close_s'])
                or opened != ms(custody['open_s']) or any(event[k] != custody[k] for k in
                ('batch', 'slot', 'material_id', 'source', 'station'))):
            raise ValueError('unconfirmed transfer')
        action = dict(index=index, slot=event['slot'], close_ms=t, verified_ms=end,
                      total_ms=end-t, strokes=[])
        for name, start, stop, initial, final in spans:
            if not t <= start < opened:
                continue
            if start != t or stop > opened:
                raise ValueError('transfer boundary mismatch')
            t = stop
            part = 'over' if '_over' in name else name.rsplit('_', 1)[-1]
            if part not in ('close', 'lift', 'over', 'approach', 'touchdown'):
                raise ValueError(name)
            totals[part] += stop-start
            stroke = dict(phase=name, kind=part, start_ms=start, actual_ms=stop-start)
            if part in ('lift', 'over', 'approach'):
                # A position written exactly at the boundary belongs to the next phase.
                values = {k: initial[k] for k in AXES}
                last = start
                for tick in range(start, stop, 4):
                    if tick in commands:
                        values.update(commands[tick])
                        last = tick
                q = tuple(initial[k] for k in AXES)
                goal = tuple(values[k] for k in AXES)
                predicted = command_ms(q, goal, pace, loaded=True)
                stroke.update(q=q, goal=goal, predicted_ms=predicted, command_ms=last-start,
                              tray_yaw=initial['tray_yaw'], measured=tuple(final[k] for k in AXES))
                if predicted != last-start or not predicted:
                    raise ValueError(f'command mismatch {name} {predicted} vs {last-start}')
            action['strokes'].append(stroke)
        kinds = [s['kind'] for s in action['strokes']]
        if (t != opened or kinds[:2] != ['close', 'lift'] or kinds[-2:] != ['approach', 'touchdown']
                or set(kinds[2:-2]) != {'over'}):
            raise ValueError('missing transfer phase')
        totals['release_to_verified'] += end-opened
        actions.append(action)
    return pace, actions, dict(totals)


def floor_axes(point):
    q = ik(*point, .190, HOME, _STEP['lift_limits_m'])
    return q['arm_yaw'], q['arm_reach']


def seat_xy(slot, tray):
    x, y = SEATS[slot]
    c, s = math.cos(tray), math.sin(tray)
    return TRAY[0]+c*x-s*y, TRAY[1]+s*x+c*y


def margin_mm(start, goal, occupied):
    """Same 65 mm exclusion as clear_tray_sweep. Allow arbitrary yaw/reach skew.

    Check the whole radial interval every <=2 degrees. At radius <=284 mm
    the nearest sample is <5 mm away, covered by the extra 5 mm over 60 mm.
    """
    if not occupied:
        return math.inf
    lo, hi = sorted((start[1], goal[1]))
    delta = goal[0]-start[0]
    steps = max(1, math.ceil(abs(delta)/math.radians(2)))
    distance = math.inf
    a, b = RAIL
    for i in range(steps+1):
        yaw = start[0]+delta*i/steps
        c, s = math.cos(yaw), math.sin(yaw)
        for x, y in occupied:
            dx, dy = x-PIVOT[0], y-PIVOT[1]
            u = c*dx+s*dy+PIVOT[0]-HOME[0]
            v = -s*dx+c*dy+PIVOT[1]-HOME[1]
            reach = min(hi, max(lo, (u*a+v*b)/(a*a+b*b)))
            distance = min(distance, math.hypot(u-reach*a, v-reach*b))
    return 1000*distance-65


def route(start, goal, occupied, pace, *, loaded, coupled=True):
    """Finite detour graph at travel height. Never turn inside the cup below it."""
    import heapq
    if len(start) != 2 or len(goal) != 2:
        raise ValueError('horizontal motion only')
    start, goal, occupied = tuple(start), tuple(goal), tuple(occupied)
    command_ms(start, goal, pace, loaded=loaded)
    if not all(math.isfinite(x) and math.isfinite(y) for x, y in occupied):
        raise ValueError('invalid obstacle')
    if margin_mm(start, start, occupied) < 2. or margin_mm(goal, goal, occupied) < 2.:
        raise ValueError('no clear transfer')
    # Include both radial-first corners, the archived outside path and partial exits.
    angles = {0., start[0], goal[0], (start[0]+goal[0])/2}
    reaches = {start[1], goal[1], -.030, .0, .020, .045}
    nodes = sorted((a, r) for a in angles for r in reaches)
    queue = [(0, (start,))]
    best = {start: 0}
    while queue:
        cost, path = heapq.heappop(queue)
        current = path[-1]
        if cost != best[current]:
            continue
        if current == goal:
            margins = [margin_mm(a, b, occupied) for a, b in zip(path, path[1:] or path)]
            return dict(ms=cost, path=path, margin_mm=min(margins) if occupied else None)
        for node in nodes:
            if not coupled and all(a != b for a, b in zip(current, node)):
                continue
            new = cost+command_ms(current, node, pace, loaded=loaded)
            if new >= best.get(node, math.inf) or margin_mm(current, node, occupied) < 2.:
                continue
            best[node] = new
            heapq.heappush(queue, (new, path+(node,)))
    raise ValueError('no clear transfer')


def transfer_plan(action, point, pace, *, coupled=True, views=None):
    """Roughing only. Keep archived tray angles and neighbours in task order."""
    index = action['index'] % 12
    slot = action['slot']
    if index not in range(3, 9) or slot != index % 3:
        raise ValueError('expected roughing action')
    placing = index < 6
    over = [s for s in action['strokes'] if s['kind'] == 'over']
    if not over or any(not math.isclose(HOME[2]+s[key][2], .190, abs_tol=.001)
                       for s in over for key in ('q', 'goal', 'measured')):
        raise ValueError('unconfirmed travel height')
    angle = over[0]['tray_yaw']
    if any(not math.isclose(s['tray_yaw'], angle, abs_tol=.001) for s in over):
        raise ValueError('tray moved during transfer')
    neighbours = range(slot+1, 3) if placing else range(slot)
    occupied = [seat_xy(i, angle) for i in neighbours]
    work = floor_axes(point)
    seat = floor_axes(seat_xy(slot, angle))
    original = over[0]['q'] if placing else over[-1]['goal']
    if not (abs(original[0]-seat[0]) <= .001 and abs(original[1]-seat[1]) <= .00006):
        raise ValueError('archived seat mismatch')
    if views is not None:
        if views['index'] != action['index']:
            raise ValueError('wrong view sequence')
        angle = views['angle']
        seat = floor_axes(seat_xy(slot, angle))
        occupied = [seat_xy(i, angle) for i in neighbours]
    start, goal = (seat, work) if placing else (work, seat)
    travel = route(start, goal, occupied, pace, loaded=True, coupled=coupled)
    old = sum(s['command_ms'] for s in over)
    # Empty access legs are separate timing estimates, outside close-to-confirm.
    ready = (0., -.030)
    origin = ready if views is None else views['second']['path'][-1]
    entry = route(origin, start, occupied, pace, loaded=False, coupled=coupled)
    exit_leg = route(goal, ready, occupied, pace, loaded=False, coupled=coupled)
    return dict(index=action['index'], point=point, tray=angle, occupied=occupied, loaded=travel,
                entry=entry, exit=exit_leg, archived_ms=old, delta_ms=travel['ms']-old)


class JointBench(PairBench):
    """Change only the loaded horizontal command component of the memory clock."""

    def __init__(self, pace, actions, *, paired):
        super().__init__()
        self.paired = paired
        self.label = 'joint-paired' if paired else 'joint-single'
        self.pace, self.actions = pace, actions
        if [a['total_ms'] for a in actions] != [t for group in self.inventory.durations for t in group]:
            raise ValueError('historical budget mismatch')
        self.inventory.durations = [list(row) for row in self.inventory.durations]
        self.routes = []

    def navigator_type(self, *args, **kwargs):
        nav = super().navigator_type(*args, **kwargs)
        if not self.paired:
            nav.plan = [(ring, ring) for ring, _ in nav.plan]
        return nav

    def plan_transfer(self, action, point):
        return transfer_plan(action, point, self.pace)

    def observe_mark(self, station, ring):
        obs = super().observe_mark(station, ring)
        if station != 'roughing' or obs is None:
            return obs
        from raspberry_pi.mission_runtime import MissionNavigationError
        site = self.rows[station].site
        i = len(self.inventory.completed_ms)
        try:
            if i >= len(self.actions) or self.actions[i]['index'] != i or (self.routes and
                    self.routes[-1]['index'] >= i):
                raise ValueError('unexpected transfer order')
            plan = self.plan_transfer(self.actions[i], site.cap or site.ground)
        except (ValueError, RuntimeError) as exc:
            self.rows[station].take_site(ring)
            raise MissionNavigationError('arm_path_unconfirmed') from exc
        phase, slot = divmod(i, 3)
        self.inventory.durations[phase][slot] += plan['delta_ms']
        self.routes.append(plan)
        return obs

    def metrics(self):
        result = super().metrics()
        result.update(paired=self.paired, routes=self.routes, rate_scale=self.pace.speed,
                      acceleration_scale=self.pace.acceleration)
        result['checks'] &= ([p['index'] for p in self.routes] ==
                             [3, 4, 5, 6, 7, 8, 15, 16, 17, 18, 19, 20])
        return result


def replay(baseline, *, paired, include_views=False):
    import tempfile
    from tests.pi_sprint_bench import _matrix
    from tests.pi_wrist_phases import mission
    scenarios = _matrix([baseline], 120, 6, early=True)
    pace, actions, totals = audit()
    bench = ViewBench if include_views else JointBench
    prefix = 'pi-joint-views-' if include_views else 'pi-joint-'
    out = Path(tempfile.mkdtemp(prefix=prefix, dir='logs'))
    print(out, totals, flush=True)
    for key, row in sorted(scenarios.items()):
        code, offset, traction, period, direction, route_name = key
        if not row['valid'] or route_name != 'centre' or 'shared_stops' in row['experiment']:
            raise ValueError('expected valid individual stops on centre route')
        mission(out, code, offset, (8, 8), traction=traction, period=period, direction=direction,
                bench=bench(pace, actions, paired=paired))
    return out


def compare(single, paired, baseline='logs/pi-sprint-9hgwuxl6', *, include_views=False):
    """Audit both clocks. Replan serial moves at the same observed points, without retiming the mission."""
    import tempfile
    from tests.pi_cruise_report import runs
    from tests.pi_sprint_bench import _matrix

    pace, actions, totals = audit()
    base = _matrix([baseline], 120, 6, early=True)
    if len(base) != 18 or not all(r['valid'] for r in base.values()):
        raise ValueError('incomplete baseline')
    expected = [i for i in range(24) if 3 <= i % 12 < 9]
    result = dict(rate=pace.speed, acceleration=pace.acceleration, phases_ms=totals,
                  archive=str(RUN), include_views=include_views, actions=actions, cases=[])
    for shared, folder in ((False, single), (True, paired)):
        seen = set()
        for key, speed, row in runs(folder):
            exp = row['experiment']
            if (key in seen or key not in base or not row['valid'] or speed != 120
                    or exp['paired'] is not shared or exp['rejected']
                    or (exp['rate_scale'], exp['acceleration_scale']) != (pace.speed, pace.acceleration)
                    or (exp['zone_m'], exp['zone_rpm'], exp['rpm_per_tick']) != (.40, 80, 6)
                    or sum(s['reused'] for s in exp['shared_stops']) != 4*shared
                    or row['sessions'] != 45-4*shared or len(exp['views']) != 36
                    or len(row['records']) != 18 or any(r['requested'] != r['mark']['number']
                                                       for r in row['records'])
                    or [r[:2] for r in row['docks']] != [r[:2] for r in base[key]['docks']]
                    or [p['index'] for p in exp['routes']] != expected):
                raise ValueError(f'inconsistent experiment: {key}')
            seen.add(key)
            costs = exp['budget_ms']
            revised = sum(totals.values()) + sum(p['delta_ms'] for p in exp['routes'])
            observation = 8640
            closes = [t for op, t in row['commands'] if op == 'close']
            if len(closes) != 24:
                raise ValueError('invalid closure count')
            serial = []
            for plan in exp['routes']:
                i = plan['index']
                action = actions[i]
                exposure = None
                if include_views:
                    record = i-3 if i < 12 else i-6
                    side = -.150 if 'side_margin_mm' in row['records'][record] else 0.
                    exposure = view_plan(i, side, pace)
                    first, second = exp['views'][record*2:record*2+2]
                    if (first['joints'] != mark_joints(0, side) or second['joints'] != mark_joints(1, side)
                            or second['stamp']-first['stamp'] != max(160, exposure['second']['ms'])+80
                            or second['stamp'] != row['docks'][i][2]
                            or closes[i]-second['stamp'] != plan['entry']['ms']
                            or row['docks'][i+1][2]-row['completed'][i] < plan['exit']['ms']):
                        raise ValueError('access time mismatch')
                    observation += exposure['index_ms'] + sum(max(0, exposure[k]['ms']-160)
                                                              for k in ('first', 'second'))
                    revised += plan['entry']['ms']+plan['exit']['ms']
                actual = transfer_plan(action, plan['point'], pace, views=exposure)
                if include_views:
                    actual['exposure'] = exposure
                if (json.loads(json.dumps(actual, allow_nan=False)) != plan or
                        row['completed'][i]-closes[i] != action['total_ms']+actual['delta_ms']):
                    raise ValueError('route does not reproduce')
                serial.append(transfer_plan(action, plan['point'], pace, coupled=False, views=exposure))
            if (costs['handling'], costs['observation'], costs['raw']) != (revised, observation, sum(row['waits'])):
                raise ValueError('inconsistent arm clock')
            result['cases'].append(dict(scenario=key, paired=shared, ms=row['ms'], budget_ms=costs,
                                        ledger=row['ledger_180s'], coupled=exp['routes'], serial=serial))
        if seen != base.keys():
            raise ValueError('missing scenarios')
    out = Path(tempfile.mkdtemp(prefix='pi-joint-audit-', dir='logs'))/'comparison.json'
    out.write_text(json.dumps(result, indent=2, allow_nan=False), encoding='utf8')
    return out


def view_plan(index, left, pace, *, angle=None):
    """At rest, index clear of all cups, then expose with every present piece as an obstacle."""
    item = index % 12
    if item not in range(3, 9):
        raise ValueError('not a roughing visit')
    slot = item % 3
    # Start and finish each roughing station at zero. Only seat zero needs 10 degrees.
    if angle is None:
        angle = math.radians(10) if slot == 0 else 0.
    previous = math.radians(10) if slot == 1 else 0.
    delta = abs(angle-previous)
    ready_margin = 1000*(radial_distance(0., -.03)-EXCLUSION)
    if not math.isfinite(angle) or ready_margin < 2.:
        raise ValueError('index clearance')
    occupied = [seat_xy(i, angle) for i in (range(slot, 3) if item < 6 else range(slot))]
    # 300 ms baseline, 48 mm radius, 0.6 m/s^2 with pieces seated.
    seconds = .300 if delta else 0.
    if occupied:
        seconds = max(seconds, 1.875*delta*math.sqrt(.048/.6),
                      math.sqrt(10/math.sqrt(3)*delta*.048/.6))
    a, b = [tuple(mark_joints(i, left)[axis] for axis in AXES[:2]) for i in (0, 1)]
    first = route((0., -.03), a, occupied, pace, loaded=False)
    second = route(a, b, occupied, pace, loaded=False)
    return dict(index=index, angle=angle, index_ms=20*math.ceil(seconds/.020),
                ready_margin_mm=ready_margin, occupied=occupied, first=first, second=second)


class ViewNavigator(PairNavigator):
    # Pay withdrawal after verification, even on a reused stop with no wheel motion.
    def dock(self, station, ring):
        self.withdraw()
        return super().dock(station, ring)

    def go_to(self, station):
        self.withdraw()
        return super().go_to(station)


class ViewBench(JointBench):
    """Include horizontal access, stationary tray indexing and the two physical view poses."""

    navigation_model = ViewNavigator

    def __init__(self, pace, actions, *, paired):
        super().__init__(pace, actions, paired=paired)
        self.label += '-views'
        self.pending_exit = self.exposure = None
        self.exits = []
        self.take_roughing_site = self.take_with_entry

    def navigator_type(self, *args, **kwargs):
        nav = super().navigator_type(*args, **kwargs)
        nav.withdraw = self.withdraw
        return nav

    def select_view(self, index):
        i = len(self.inventory.completed_ms)
        if 3 <= i % 12 < 9:
            if index == 0:
                expected = list(range(i % 3, 3) if i % 12 < 6 else range(i % 3))
                if [j for j, p in enumerate(self.inventory.tray) if p is not None] != expected:
                    return False
                try:
                    self.exposure = view_plan(i, self.view_left, self.pace)
                except (RuntimeError, ValueError):
                    return False
                self.sleep(self.exposure['index_ms']/1000)
            leg = self.exposure['second' if index else 'first']
            # WristBench already charges 160 ms per pose. Only add the excess.
            self.sleep(max(0, leg['ms']-160)/1000)
        return super().select_view(index)

    def plan_transfer(self, action, point):
        if not self.exposure or self.exposure['index'] != action['index']:
            raise ValueError('unconfirmed views')
        plan = transfer_plan(action, point, self.pace, views=self.exposure)
        plan['exposure'] = self.exposure
        return plan

    def take_with_entry(self, ring):
        site = self.rows['roughing'].take_site(ring)
        i = len(self.inventory.completed_ms)
        if (site is None or not self.routes or self.routes[-1]['index'] != i
                or self.pending_exit is not None or any(self.rpm)):
            return None
        # Consume the fresh authorization before leaving the second view.
        self.pending_exit = self.routes[-1]
        self.sleep(self.pending_exit['entry']['ms']/1000)
        return site

    def withdraw(self):
        plan = self.pending_exit
        if plan is None:
            return
        if (len(self.inventory.completed_ms) != plan['index']+1 or any(self.rpm)
                or self.inventory.arm.held is not None):
            from raspberry_pi.mission_runtime import MissionNavigationError
            raise MissionNavigationError('withdraw_unconfirmed')
        self.sleep(plan['exit']['ms']/1000)
        self.exits.append(plan['index'])
        # Only now include the empty approach in the budget of the finished item.
        # ArmPlant has already used the original close-to-confirm duration.
        phase, slot = divmod(plan['index'], 3)
        self.inventory.durations[phase][slot] += plan['entry']['ms']
        self.pending_exit = None

    def metrics(self):
        result = super().metrics()
        result['checks'] &= self.exits == [plan['index'] for plan in self.routes]
        budget = result['budget_ms']
        if budget:
            # Parent assigns all post-confirmation time before docking to navigation.
            for plan in self.routes:
                cost = plan['exit']['ms']
                budget['navigation'] -= cost
                budget['handling'] += cost
                if plan['index'] % 12 == 8:
                    budget['transfers'] -= cost
        return result
