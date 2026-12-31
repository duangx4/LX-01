"""Read-only comparison of complete single-wrist search matrices and strict ledgers."""
from collections import Counter
from dataclasses import asdict
import json
import math
from pathlib import Path
from statistics import mean, median
import tempfile

from raspberry_pi.task_plan import competition_task
from tests.pi_arm_timing import Pace, audit, command_ms, transfer_plan, view_plan
from tests.pi_cruise_bench import ObservedWindow, SharedWindow
from tests.pi_cruise_report import runs
from tests.pi_dwell import turntable
from tests.pi_empty_arm import ROUGH, archived_access, charge_access
from tests.pi_raw_search import READY, SCOUT, SIDE_REACH, STAGES, TURN_SCOUT, breakdown
from tests.pi_wrist_bench import WristBench, mark_joints, wrist_pose


def _observe(gate, frame, epoch, *, scan=False):
    """Replay the two motion estimators from measured points, without the plant clock."""
    t = frame['ms']
    if scan:
        points = frame['points']
    else:
        colour = frame['colour']
        ObservedWindow.observe(gate, t, epoch, colour, frame['point'])
        points = frame['others']
        if str(colour) in points:
            raise ValueError('target duplicated as neighbour')
    if not points.keys() <= {'1', '2', '3'}:
        raise ValueError('unknown witness colour')
    for other in gate.frames:
        gate._track(t, epoch, other, points.get(str(other)))
    if gate.motion_ms != frame['motion_ms']:
        raise ValueError('motion timestamp does not reproduce')


def _scan(scan, gate, arrival, start, pace, bridge, after_turn, segments):
    frames = scan['frames']
    goal = TURN_SCOUT if after_turn else SCOUT
    leg = command_ms(READY, goal, pace, loaded=False)
    epoch = scan['view']['epoch']
    pose = wrist_pose(epoch, dict(arm_yaw=goal[0], arm_reach=goal[1], arm_lift=0.))
    moves = [s for s in segments if arrival <= s['start'] < start]
    if ([s['kind'] for s in moves] != ['turn', 'slow'] or
            moves[int(after_turn)]['start'] != scan['end'] or
            (not after_turn and scan['start'] != arrival) or
            (after_turn and not (moves[0]['start'] == arrival < scan['start']))):
        raise ValueError('scout outside parked approach')
    if (not 3 <= len(frames) <= (7 if bridge else 5) or asdict(pose) != scan['view']
            or scan['leg_ms'] != leg or scan['end'] > start
            or frames[-1]['ms']+leg+160 != scan['end']):
        raise ValueError('invalid scout timing')
    for i, frame in enumerate(frames):
        if frame['ms'] != scan['start']+leg+240+i*160:
            raise ValueError('scout exposure gap')
        _observe(gate, frame, epoch, scan=True)
    return scan['end']-scan['start']


def audit_search(row, disc=None):
    """Use with checked() results, not raw JSON: ledger_180s is reconstructed from JSONL."""
    exp = row['experiment']
    search = exp['search']
    parts = breakdown(row)
    pace = Pace(exp['rate_scale'], exp['acceleration_scale'])
    task = competition_task(row['code'])
    colours = sum(task['batches'], [])
    if (not row['valid'] or row['picks'] != [c+6*(i//3) for i, c in enumerate(colours)]
            or len(exp['views']) != 36 or len(row['records']) != 18 or exp['rejected']
            or any(r['requested'] != r['mark']['number'] for r in row['records'])
            or sum(p['reused'] for p in exp['shared_stops']) != 4*exp['paired']
            or (exp['zone_m'], exp['zone_rpm'], exp['rpm_per_tick']) != (.4, 80, 6)
            or len(search['reasons']) != len(row['switches'])):
        raise ValueError('unexpected station or search profile')
    scans = search.get('scans', [])
    if len(scans) != 2*search.get('scout', False):
        raise ValueError('missing scout')
    disc = disc if disc is not None else WristBench().disc
    gate = SharedWindow(disc, exp['minimum_dwell_ms'])
    motion = turntable(row['offset'], exp['period_s'], exp['direction'], row.get('dwells_ms'))
    aim_calls = {t: (seen, allowed) for t, seen, allowed in search['aims']}
    scan_ms = 0
    reach = search['watch_reach']
    previous = reach
    turn_ms = command_ms((2.94, reach), (-2.94, reach), pace, loaded=False) if search.get('profiled') else 490
    visited = set()
    for pick, item in enumerate(parts):
        if pick % 3 == 0:
            visited.clear()
        if scans and pick % 3 == 0:
            arrival = row['arrivals'][pick][1]
            scan_ms += _scan(scans[pick//3], gate, arrival, item['start'], pace,
                             search.get('bridge', False), search.get('after_turn', False), exp['segments'])
        samples = [s for s in search['samples'] if item['start'] < s['ms'] <= item['close']]
        changes = [c for c in search['changes'] if c['pick'] == pick]
        switches = [s for s in row['switches'] if s[1] == pick]
        active = 0
        for i, change in enumerate(changes):
            yaw = (2.94, -2.94)[change['index']]
            goal = reach
            if search.get('focus') and len(visited) == 2:
                remaining, = set(disc.windows)-visited
                if abs(remaining[0]) > .022 and remaining[0]*yaw < 0:
                    goal = SIDE_REACH
            pose = wrist_pose(change['pose']['epoch'], dict(arm_yaw=yaw, arm_reach=goal, arm_lift=0.))
            radial = command_ms((yaw, previous), (yaw, goal), pace, loaded=False)
            if (change.get('reach', reach) != goal or asdict(pose) != change['pose']
                    or change['end']-change['start'] != 160+radial
                    or i and (change['index'] == changes[i-1]['index'] or switches[i-1][2] != 5.88
                               or change['start']-switches[i-1][0] != turn_ms)):
                raise ValueError('invalid wrist transition')
            previous = goal
        for sample in samples:
            t = sample['ms']
            if active < len(switches) and switches[active][0] < t:
                active += 1
            if (sample['colour'] != colours[pick] or t < item['close'] and
                    sample['epoch'] != changes[active]['pose']['epoch']):
                raise ValueError('wrong target or exposure pose')
            _observe(gate, sample, sample['epoch'])
            if t in aim_calls and aim_calls[t] != (gate.motion_ms, gate.can_aim(t)):
                raise ValueError('invalid aim decision')
        for sample in samples[-6:]:
            if (not any(math.dist(sample['point'], xy) < .022 for xy in disc.windows)
                    or not disc.reachable(sample['point'])):
                raise ValueError('unreachable quiet target')
        seen = item['seen']
        if (not gate.can_close(item['close']) or seen != gate.motion_ms or
                motion.angle((seen-1)/1000) == motion.angle((seen+1)/1000)):
            raise ValueError('no current motion evidence')
        visited.add(min(disc.windows, key=lambda w: math.dist(samples[-1]['point'], w)))
    if ([list(a) for a in gate.authorizations] != exp['authorizations'] or
            [list(w) for w in gate.witnesses] != exp['witnesses']):
        raise ValueError('witness history mismatch')
    budget = exp['budget_ms']
    handling = 94880+sum(p['delta_ms']+p['entry']['ms']+p['exit']['ms'] for p in exp['routes'])
    if (budget['raw'] != sum(row['waits']) or budget['handling'] != handling
            or budget['observation'] != (17720 if exp['paired'] else 17400)+scan_ms):
        raise ValueError('search time not charged exactly once')
    flat = [l[-1] for l in row['landings'] if l[2][0] in ('ring', 'staging')]
    upper = [l[-1] for l in row['landings'] if l[2][0] == 'stack']
    if ((len(row['landings']), len(flat), len(upper), len(row['layers'])) != (24, 9, 3, 450)
            or any(not 0 <= d < 1.5 for d in flat+upper+row['layers'])):
        raise ValueError('placement failed strict tolerance')
    return parts


def audit_routes(row, pace, actions, strokes=None):
    """Reconstruct horizontal costs and optional vertical strokes from the archive."""
    exp = row['experiment']
    closes = [t for op, t in row['commands'] if op == 'close']
    opens = [t for op, t in row['commands'] if op == 'open']
    if (len(closes) != 24 or len(opens) != 24 or tuple(p['index'] for p in exp['routes']) != ROUGH
            or (exp['rate_scale'], exp['acceleration_scale']) != (pace.speed, pace.acceleration)):
        raise ValueError('unexpected arm profile')
    intervals = []
    for route in exp['routes']:
        i = route['index']
        j = i-3 if i < 12 else i-6
        first, second = exp['views'][2*j:2*j+2]
        left = -.150 if 'side_margin_mm' in row['records'][j] else 0.
        view = view_plan(i, left, pace)
        plan = transfer_plan(actions[i], route['point'], pace, views=view)
        plan['exposure'] = view
        if strokes is not None:
            charge_access(plan, strokes)
        if (json.loads(json.dumps(plan, allow_nan=False)) != route
                or first['joints'] != mark_joints(0, left) or second['joints'] != mark_joints(1, left)
                or second['stamp']-first['stamp'] != max(160, view['second']['ms'])+80
                or second['stamp'] != row['docks'][i][2] or second['stamp'] != row['records'][j]['captured_ms']
                or closes[i]-second['stamp'] != plan['entry']['ms']
                or row['completed'][i]-closes[i] != actions[i]['total_ms']+plan['delta_ms']
                or row['docks'][i+1][2]-row['completed'][i] < plan['exit']['ms']
                or not closes[i] < opens[i] < row['completed'][i]):
            raise ValueError(f'arm route mismatch: {i}')
        intervals.append((closes[i]-second['stamp'], opens[i]-second['stamp']))
    return intervals


def _summary(rows, parts, intervals):
    return dict(count=len(rows), mean_ms=mean(r['ms'] for r in rows),
                fastest_ms=min(r['ms'] for r in rows), slowest_ms=max(r['ms'] for r in rows),
                ledger_180s=Counter(r['ledger_180s'] for r in rows),
                loaded_180s=sum(r['completed'][14] <= 180000 for r in rows),
                complete_180s=sum(r['ms'] <= 180000 for r in rows),
                loaded_ms=mean(r['completed'][14] for r in rows),
                budget_ms={k: mean(r['experiment']['budget_ms'][k] for r in rows)
                           for k in ('navigation', 'observation', 'raw', 'handling')},
                switches=sum(len(r['switches']) for r in rows),
                flat_mm=max(l[-1] for r in rows for l in r['landings'] if l[2][0] in ('ring', 'staging')),
                layer_mm=max(max(r['layers']) for r in rows),
                stack_mm=max(l[-1] for r in rows for l in r['landings'] if l[2][0] == 'stack'),
                max_view_to_close_ms=max(i[0] for i in intervals), max_view_to_open_ms=max(i[1] for i in intervals),
                waits_ms=[mean(r['waits'][i] for r in rows) for i in range(6)],
                stages_ms=[{k: mean(p[i]['stages'][k] for p in parts) for k in STAGES} for i in range(6)],
                turning_ms=[mean(p[i]['rotation_ms'] for p in parts) for i in range(6)])


def compare(baseline, candidate, keys, *, threshold, lower_ms=11500, dwells_ms=None, empty=False,
            base_threshold=(8, 8)):
    """Compare exactly the requested cases. Never emit a survivors-only mean."""
    expected = sorted(keys)
    if not expected or len(set(expected)) != len(expected):
        raise ValueError('missing or duplicate scenarios')
    pace, actions, _ = audit()
    strokes = archived_access(actions) if empty else None
    disc = WristBench().disc
    result = dict(folders=[str(baseline), str(candidate)], lower_ms=lower_ms,
                  dwells_ms=dwells_ms, vertical=empty, failures=[], cases=[])
    groups = []
    for label, folder, policy in (('baseline', baseline, base_threshold), ('candidate', candidate, threshold)):
        group = {}
        profile = None
        for key, rpm, row in runs(folder, threshold=policy, lower_ms=lower_ms, dwells_ms=dwells_ms):
            if key in group or rpm != 120 or key[-1] != 'centre':
                raise ValueError('duplicate or unexpected search run')
            exp = row['experiment']
            search = exp['search']
            config = dict(paired=exp['paired'], threshold=policy, **{name: search.get(name, False) for name in
                          ('watch_reach', 'track', 'guide', 'lead', 'scout', 'bridge', 'after_turn', 'focus', 'profiled')})
            if profile is not None and config != profile:
                raise ValueError('mixed search profiles')
            profile = config
            if not row['valid']:
                result['failures'].append(dict(group=label, key=key, failure=row['failure'],
                                               completed=len(row['completed']), ms=row['ms']))
                group[key] = (row, None, None)
                continue
            group[key] = row, audit_search(row, disc), audit_routes(row, pace, actions, strokes)
        if sorted(group) != expected:
            raise ValueError('incomplete search matrix')
        result[label] = dict(profile=profile, passed=sum(r['valid'] for r, _, _ in group.values()))
        groups.append(group)
        if result[label]['passed'] == len(group):
            rows, parts, intervals = zip(*group.values())
            result[label].update(_summary(rows, parts, [i for visits in intervals for i in visits]))
    if not result['failures']:
        for key in expected:
            a, b = [group[key][0] for group in groups]
            if [d[:2] for d in a['docks']] != [d[:2] for d in b['docks']]:
                raise ValueError('changed task sequence')
            result['cases'].append(dict(key=key, saved_ms=a['ms']-b['ms'],
                                         loaded_saved_ms=a['completed'][14]-b['completed'][14],
                                         ledger=[a['ledger_180s'], b['ledger_180s']], waits=[a['waits'], b['waits']]))
        saved = [c['saved_ms'] for c in result['cases']]
        result.update(mean_saved_ms=mean(saved), median_saved_ms=median(saved),
                      faster=sum(v > 0 for v in saved), slower=sum(v < 0 for v in saved), tied=saved.count(0))
    return result


def save_report(**comparisons):
    out = Path(tempfile.mkdtemp(prefix='pi-search-audit-', dir='logs'))/'comparison.json'
    out.write_text(json.dumps(comparisons, indent=2, allow_nan=False), encoding='utf8')
    return out
