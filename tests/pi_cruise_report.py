"""Read-only audit of guarded, soft-stop Pi cruise comparisons."""
from collections import Counter
import json
from pathlib import Path
from statistics import mean
import sys

from raspberry_pi.task_ledger_batch import audit_file
from raspberry_pi.task_plan import competition_task
from simulation.webots.mecanum.lx01_timed_replay import pi_ledger_window
from tests.pi_dwell import turntable


def item_times(events, code):
    """Validate individual transfers separately from the batch-level ledger."""
    task = competition_task(code)
    phases = ('raw_pick', 'roughing_confirmed', 'roughing_retrieve', 'staging_confirmed')
    times = []
    for event in events:
        if event['state'] not in phases:
            continue
        batch, index = divmod(len(times), 12)
        phase, tray = divmod(index, 3)
        if (batch > 1 or event['state'] != phases[phase] or event['batch'] != batch+1 or
                event['code'] != task['batches'][batch][tray] or
                phase in (0, 2) and event['tray'] != tray or
                phase in (1, 2) and event['ring'] != task['roughing_slots'][batch][tray] or
                phase == 3 and event['ring'] != task['staging_slots'][batch][tray]):
            raise ValueError('transfer order mismatch')
        times.append(round(event['time_s']*1000))
    if len(times) != 24 or times != sorted(times) or events[0]['time_s'] != 0:
        raise ValueError('invalid transfer timeline')
    return times


def checked(path, *, threshold=(8, 8), lower_ms=11500, dwells_ms=None):
    row = json.loads(path.read_text(encoding='utf8'))
    exp = row['experiment']
    rpm = exp['cruise_rpm']
    if (not exp['soft_stop'] or exp['authorizations'] is None or row['continuous']
            or row['threshold'] != list(threshold) or exp.get('minimum_dwell_ms', 11500) != lower_ms
            or row.get('dwells_ms') != (None if dwells_ms is None else list(dwells_ms))):
        raise ValueError(f'{path}: mismatched policy')
    ledger = path.with_suffix('.jsonl')
    period, direction = exp.get('period_s', 8.), exp.get('direction', 1)
    key = row['code'], row['offset'], row['traction'], period, direction, exp.get('route', 'centre')
    if row['valid']:
        audit = audit_file(ledger)
        early = pi_ledger_window(ledger)
        events = [json.loads(line) for line in ledger.read_text(encoding='utf8').splitlines()]
        confirmed = item_times(events, row['code'])
        items = sum(t <= 180000 for t in confirmed)
        # Only batch_loaded and batch_recovered commit their three transfers.
        expected = items - items % 3 if items // 3 in (0, 2, 4, 6) else items
        row['ledger_180s'] = early['confirmation_events']
        if (audit['status'] != 'complete' or audit['confirmation_events'] != 24 or
                events[0]['observation']['text'] != row['code'] or confirmed != row['completed'] or
                early['status'] not in ('complete', 'incomplete') or row['ledger_180s'] != expected or
                items != row['confirmed_180s'] or row['ms'] != row['completed'][-1]):
            raise ValueError(f'{path}: ledger mismatch')
        if not (row['sweep'] and exp['checks'] and exp['peak_rpm'] == rpm and exp['cap_ms'] > 0
                and exp['slow_peak_rpm'] <= 20 and row['scans'] == 36 and len(row['docks']) == 24):
            raise ValueError(f'{path}: cruise or docking not demonstrated')
        budget = exp['budget_ms']
        if sum(budget[k] for k in ('navigation', 'raw', 'handling', 'observation')) != row['ms']:
            raise ValueError(f'{path}: inconsistent time budget')
        motion = turntable(row['offset'], period, direction, dwells_ms)
        if type(lower_ms) is not int or not 0 < lower_ms <= min(11500, min(dwells_ms or (12000,))):
            raise ValueError(f'{path}: unsubstantiated minimum dwell')
        for stamp, colour, u, v in exp.get('witnesses') or ():
            if (colour not in (1, 2, 3) or not 0 < stamp < row['ms'] or
                    not (.48 <= u*direction <= 1.18 and .48 <= v*direction <= 1.18 and abs(u-v) <= .25)
                    or motion.angle((stamp-1)/1000) == motion.angle((stamp+1)/1000)):
                raise ValueError(f'{path}: invalid motion witness at {stamp}')
        commands = row['commands']
        starts = [i for i, (op, _) in enumerate(commands) if op == 'close' and i and commands[i-1][0] == 'aim']
        if len(starts) != 6 or len(exp['authorizations']) != 6:
            raise ValueError(f'{path}: missing raw pickups')
        for i, (seen, allowed) in zip(starts, exp['authorizations']):
            op, end = commands[i+1]
            close = commands[i][1]
            if not (op == 'lift' and seen < allowed == close < end < seen+lower_ms
                    and motion.angle(close/1000) == motion.angle(end/1000)):
                raise ValueError(f'{path}: unsafe raw close at {close}')
    return key, rpm, row


def runs(directory, *, threshold=(8, 8), lower_ms=11500, dwells_ms=None):
    paths = list(Path(directory).glob('*.json'))
    if {p.stem for p in paths} != {p.stem for p in Path(directory).glob('*.jsonl')}:
        raise ValueError('orphan ledger or result')
    for path in paths:
        yield checked(path, threshold=threshold, lower_ms=lower_ms, dwells_ms=dwells_ms)


def profile_pairs(baselines, candidates, expected_cases, *, shared=False):
    """Match by the full scenario, never by filename, directory order or outcome."""
    groups = []
    for candidate, directories in ((False, baselines), (True, candidates)):
        extended = candidate or shared
        group = {}
        for directory in directories:
            for key, rpm, row in runs(directory):
                exp = row['experiment']
                if (exp.get('extended', False) is not extended or extended and rpm != 45 or
                        (exp.get('witnesses') is not None) != (candidate and shared)):
                    raise ValueError('unexpected profile')
                if rpm != 45:
                    continue
                if key in group:
                    raise ValueError(f'duplicate profile: {key}')
                if row['valid']:
                    budget = exp['budget_ms']
                    if (budget['handling'], budget['observation'], budget['raw']) != (
                            94880, 8640, sum(row['waits'])):
                        raise ValueError('changed time budget')
                    if extended:
                        segments = exp['segments']
                        fast = {s['kind'] for s in segments if s['peak'] > 20}
                        if (fast != {'turn', 'ring', 'transfer'} or
                                any(s['peak'] > s['rpm'] or s['rpm'] != (20 if s['kind'] == 'slow' else 45)
                                    for s in segments) or len(exp['scan_errors_mm']) != 6 or
                                not all(0 <= error <= 20 for error in exp['scan_errors_mm'])):
                            raise ValueError('invalid extended profile')
                group[key] = row
        groups.append(group)
    base, candidate = groups
    if not base or len(base) != expected_cases or base.keys() != candidate.keys():
        raise ValueError('incomplete profile matrix')
    return [(base[k], candidate[k]) for k in sorted(base)]


def report(directory, expected_cases, speeds=(20, 45, 60)):
    cases = {}
    for key, rpm, row in runs(directory):
        if row['experiment'].get('extended', False):
            raise ValueError('use profile_pairs for extended profiles')
        group = cases.setdefault(key, {})
        if rpm in group:
            raise ValueError(f'duplicate run: {key} {rpm}')
        group[rpm] = row
    if not cases or len(cases) != expected_cases or any(set(g) != set(speeds) for g in cases.values()):
        raise ValueError('incomplete cruise matrix')
    for rpm in speeds:
        good = [g[rpm] for g in cases.values() if g[rpm]['valid']]
        failures = [(k, g[rpm]['failure'], len(g[rpm]['completed'])) for k, g in cases.items() if not g[rpm]['valid']]
        pairs = [(g[20], g[rpm]) for g in cases.values() if g[20]['valid'] and g[rpm]['valid']]
        stats = dict(rpm=rpm, passed=len(good), failures=failures, pairs=len(pairs))
        if pairs:
            saved = [base['ms']-run['ms'] for base, run in pairs]
            stats.update(saved_ms=[min(saved), mean(saved), max(saved)],
                         nav_saved_ms=mean(base['experiment']['budget_ms']['navigation']-
                                           run['experiment']['budget_ms']['navigation'] for base, run in pairs))
        if good:
            stats.update(mean_ms=mean(r['ms'] for r in good), worst_ms=max(r['ms'] for r in good),
                         at180=Counter(r['ledger_180s'] for r in good),
                         items_at180=Counter(r['confirmed_180s'] for r in good),
                         flat_mm=max(l[-1] for r in good for l in r['landings'] if l[2][0] in ('ring', 'staging')),
                         layer_mm=max(max(r['layers']) for r in good),
                         stop_mm=max(s['tail_mm'] for r in good for s in r['experiment']['stops']))
        yield stats


if __name__ == '__main__':
    for result in report(sys.argv[1], int(sys.argv[2])):
        print(json.dumps(result))
