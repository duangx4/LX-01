"""Offline STEP referee. Only observed prefixes count, never a run's final verdict."""
import argparse
from collections import deque
import json
import math
from pathlib import Path

from raspberry_pi.task_plan import competition_task
from raspberry_pi.task_ledger_batch import audit_payload
from .lx01_mission_audit import handoffs
from .lx01_pick import SEATS
from .lx01_release_audit import EPS_S, FINGERS, NEEDED, STEP_S, check_window


def pi_ledger_window(path, cutoff_s=180.):
    """Count Pi inventory confirmations since task start, not STEP contact evidence."""
    if not math.isfinite(cutoff_s) or cutoff_s < 0:
        raise ValueError('invalid Pi cutoff')
    rows = []
    with Path(path).open(encoding='utf8') as stream:
        for line in stream:
            row = json.loads(line)
            now = row['time_s']
            if not math.isfinite(now) or (rows and now < rows[-1]['time_s']):
                raise ValueError('invalid Pi event time')
            if not rows:
                if row['state'] != 'task_confirmed':
                    raise ValueError('missing Pi task start')
                deadline = now + cutoff_s
            if now > deadline:
                break
            rows.append(row)
    return audit_payload({'events': rows}, source=str(path))


def planar_estimate(error_mm):
    """2027 pp. 4-5, table 3: cumulative diameter increments, upright part.

    Tangency goes to the worse ring: the outer edge must remain visible.
    This is a geometric comparison metric, not an optical or official verdict.
    """
    if not math.isfinite(error_mm) or error_mm < 0:
        raise ValueError('invalid planar offset')
    for ring, (radius, points) in enumerate(zip((1.5, 4, 7.5, 12.5, 17.5, 22.5),
                                               (15, 10, 7, 5, 3, 1)), 1):
        if error_mm < radius:
            return {'ring': ring, 'points': points}
    return {'ring': None, 'points': 0}


def _time(value):
    # Webots writes e.g. 47.916000000000004. Compare ticks, not float noise.
    if type(value) not in (float, int) or not math.isfinite(value) or value < 0:
        raise ValueError('invalid timestamp')
    t = round(value / STEP_S) * 4 / 1000
    if abs(t - value) > EPS_S:
        raise ValueError('timestamp off the 4 ms grid')
    return t


def _prefix(path, cutoff, *, period=None, commands=False):
    previous = 0.
    with path.open(encoding='utf8') as stream:
        for index, line in enumerate(stream, 1):
            row = json.loads(line)
            t = _time(row['time_s' if commands else 't'])
            if t > cutoff:
                break
            if commands:
                if row['seq'] != index or t < previous:
                    raise ValueError(f'{path.name}:{index}: invalid command order')
            elif t <= previous or (period and abs(t - previous - period) > EPS_S):
                raise ValueError(f'{path.name}:{index}: duplicate, disordered or missing step')
            previous = t
            yield t, row
    if period and round(previous + period, 9) <= cutoff:
        raise ValueError(f'{path.name}: truncated at {previous}s')


def _commands(folder, cutoff, events):
    index = 0
    previous = None
    seen = False
    for t, row in _prefix(folder / 'mobile_actuators.jsonl', cutoff, commands=True):
        seen = True
        if (row['device'], row['method']) != ('arm_grip', 'setPosition'):
            continue
        if not math.isfinite(row['value']) or previous == t:
            raise ValueError('invalid or duplicate gripper command')
        previous = t
        closing = row['value'] <= 0
        if not closing and (index == len(events) or 'close_s' not in events[index]):
            continue  # Already open: initialisation and stow are not transfers.
        if index == len(events) or (closing and 'close_s' in events[index]):
            raise ValueError('extra or repeated close')
        if closing:
            events[index]['close_s'] = t
        else:
            events[index]['open_s'] = t
            index += 1
    if not seen:
        raise ValueError('missing command stream')


def _contacts(folder, cutoff, events):
    index = suspended = free = 0
    window = deque(maxlen=NEEDED)
    last = None
    for t, row in _prefix(folder / 'mobile_trace.jsonl', cutoff, period=STEP_S):
        last = {'t': t, 'phase': row['phase']}
        if index == len(events):
            continue
        event = events[index]
        if t <= event.get('close_s', math.inf):
            continue
        if t > event.get('following_close_s', math.inf):
            raise ValueError(f'handoff {index+1}: next grip before jaw-free support')
        if (row['material_id'], row['material_code']) != (event['material_id'], event['colour']):
            raise ValueError(f'handoff {index+1}: unexpected physical piece at {t}')
        contacts = set(row['material_contacts'])
        if t <= event.get('open_s', math.inf):
            window.append(row)
            if FINGERS <= contacts and event['source'] in contacts:
                event.setdefault('source_contact_s', t)
            suspended = suspended + 1 if 'source_contact_s' in event and contacts == FINGERS else 0
            if suspended == NEEDED:
                event.setdefault('lift_s', t)
            if t != event.get('open_s'):
                continue
            checked = check_window(window, event['close_s'], t, event['support'], event['colour'])
            if 'lift_s' not in event or checked['violations']:
                raise ValueError(f'handoff {index+1}: unproven pickup or release: {checked["violations"]}')
            if event['mark'] is not None:
                x, y, z = row['material_world_m']
                level = .030 if event['support'] == 'floor' else .090
                if not (math.dist((x, y), event['mark']) <= .010 and abs(z - level) <= .0015):
                    raise ValueError(f'handoff {index+1}: wrong mark or layer')
            event['supported_open_s'] = t
            continue
        free = free + 1 if contacts == {event['support']} else 0
        if free == NEEDED:
            event['jaw_free_s'] = t
            index += 1
            window.clear()
            suspended = free = 0
    return last


def _cargo(folder, cutoff, events):
    # A roughing placement is measured up to that piece's own retrieval, not at EOF.
    active = {}
    waiting = deque(e for e in events if 'jaw_free_s' in e)
    for t, row in _prefix(folder / 'cargo_trace.jsonl', cutoff, period=16*STEP_S):
        while waiting and waiting[0]['jaw_free_s'] <= t:
            event = waiting.popleft()
            active[event['material_id']] = event
        for piece, event in list(active.items()):
            if t > event.get('next_grip_s', math.inf):
                del active[piece]
                continue
            item = row['items'][str(piece)]
            if event['station'] == 'tray':
                error = math.dist(item['in_tray_m'], (*SEATS[event['slot']], .033))
                if not (error <= .004 and 0 <= item['tilt_deg'] <= 4):
                    raise ValueError(f'piece {piece}: off seat at {t}')
                event['peak_seat_mm'] = max(event.get('peak_seat_mm', 0.), error*1000)
            else:
                x, y, z = item['world_m']
                error = math.dist((x, y), event['mark'])
                flat = event['support'] == 'floor'
                if not (error <= .010 and abs(z - (.030 if flat else .090)) <= (.001 if flat else .0015)
                        and 0 <= item['tilt_deg'] <= (2 if flat else 3)):
                    raise ValueError(f'piece {piece}: unstable placement at {t}')
                if flat:
                    event['planar'] = dict(error_mm=error*1000, **planar_estimate(error*1000))
                    if error*1000 > event.get('peak_error_mm', -1):
                        event.update(peak_error_mm=error*1000, peak_error_s=t)
            event.setdefault('first_observed_s', t)
            event['last_observed_s'] = t


def _stacks(folder, cutoff, events):
    stacks = deque(e for e in events if e['support'].startswith('stack_base_') and 'jaw_free_s' in e)
    if not stacks or not (folder / 'stack_trace.jsonl').is_file():
        return
    nodes = set()
    for t, row in _prefix(folder / 'stack_trace.jsonl', cutoff):
        if not stacks:
            raise ValueError('unexpected stack sample')
        event = stacks[0]
        pair = [row['lower_node_id'], row['upper_node_id']]
        if 'nodes' not in event:
            if len(set(pair)) != 2 or nodes.intersection(pair):
                raise ValueError('reused physical stack node')
            nodes.update(pair)
            event.update(nodes=pair, samples=0, supported=0)
        lower, upper = row['lower'], row['upper']
        contacts = set(row['upper_contacts'])
        if not (row['lower_id'] == event['colour'] and row['upper_id'] == event['material_id']
                and pair == event['nodes'] and event['jaw_free_s'] < t < event.get('following_close_s', math.inf)
                and (not event['samples'] or abs(t - event['stack_s'] - STEP_S) <= EPS_S)
                and math.dist(lower[:2], event['mark']) <= .010 and math.dist(upper[:2], lower[:2]) <= .010
                and abs(lower[2] - .030) <= .0015 and abs(upper[2] - lower[2] - .060) <= .0015
                and 0 <= row['tilt_deg'] <= 3 and contacts <= {event['support']}):
            raise ValueError(f'inconsistent stack evidence at {t}')
        event['stack_s'] = t
        event['samples'] += 1
        event['supported'] += int(event['support'] in contacts
                                  and any(abs(p[2]) <= .001 for p in row['base_floor_points'])
                                  and any(abs(p[2] - lower[2] - .030) <= .001 for p in row['between']))
        if event['samples'] == 150:
            if event['supported'] < 120:
                raise ValueError('insufficient two-layer contact')
            event['stack_verified_s'] = t
            stacks.popleft()


def _frames(folder, frames, prefix, cutoff):
    import cv2

    previous = -1.
    for i, frame in enumerate(frames):
        t = _time(frame['time_s'])
        if t > cutoff:
            break
        name = f'{prefix}_{i:02d}.png'
        if frame['image'] != name or t <= previous:
            raise ValueError(f'invalid frame order: {name}')
        previous = t
        image = cv2.imread(str(folder / name)) if (folder / name).is_file() else None
        yield t, frame, image


def _pixels(folder, cutoff, task, events):
    """Use result.json only as a timestamped frame index, not as physical proof."""
    index = folder / 'result.json'
    evidence = dict(qr_s=None, readbacks=0, picks=None, places=None, missing=[])
    if not index.is_file():
        evidence['missing'].append('frame_index')
        return evidence
    from raspberry_pi.task_display import render_task
    from raspberry_pi.vision import decode_task
    import numpy as np

    data = json.loads(index.read_text(encoding='utf8'))
    previous = None
    for t, frame, image in _frames(folder, data.get('qr_frames', []), 'qr', cutoff):
        hit = decode_task(image, quarter_turn=True) if image is not None else None
        match = hit and hit['text'] == frame['text'] == task and 0 <= frame['peak_wheel_rad_s'] <= .05
        if match and previous is not None and abs(t - previous - .064) <= EPS_S:
            evidence['qr_s'] = t
        previous = t if match else None
    if evidence['qr_s'] is None:
        evidence['missing'].append('two_matching_qr_exposures')
    elif evidence['qr_s'] >= events[0].get('close_s', math.inf):
        raise ValueError('pickup before QR confirmation')

    picks = places = 0
    for i, (t, frame, image) in enumerate(_frames(folder, data.get('display_frames', []), 'task_display', cutoff)):
        if image is None:
            evidence['missing'].append(frame['image'])
            break
        if i == 0:
            operation, piece = 'confirmed', None
            earliest = evidence['qr_s'] or 0.
        elif i <= len(events):
            event = events[i-1]
            piece = event['material_id']
            if event['station'] == 'tray':
                operation = 'raw_pick' if event['source'] == 'raw_table' else 'rough_pick'
                picks += 1
                earliest = event.get('lift_s', math.inf)
            else:
                operation = event['station'] + '_place'
                places += 1
                earliest = event.get('verified_s', math.inf)
        elif i == len(events)+1:
            operation, piece = 'garage', None
            earliest = events[-1].get('verified_s', math.inf)
        else:
            raise ValueError('extra display frame')
        if (t < earliest or (frame['event'], frame['piece']) != (operation, piece)
                or (frame['text'], frame['picks'], frame['places']) != (task, picks, places)
                or not np.array_equal(image, render_task(task, picks, places))):
            raise ValueError(f'display contradicts physical sequence at {t}')
        if piece is not None:
            event['display_s'] = t
        evidence.update(readbacks=i+1, picks=picks, places=places, last_s=t, last_event=operation)
    if not evidence['readbacks'] or any('verified_s' in e and 'display_s' not in e for e in events):
        evidence['missing'].append('display_updates')
    return evidence


def _summarize(events):
    verified = []
    first_missing = None
    for index, event in enumerate(events):
        required = ['close_s', 'source_contact_s', 'lift_s', 'supported_open_s', 'jaw_free_s', 'first_observed_s']
        if event['support'].startswith('stack_base_'):
            required.append('stack_verified_s')
        event['missing'] = [key for key in required if key not in event]
        if event['missing']:
            if first_missing is None:
                first_missing = {
                    'index': index,
                    'batch': event['batch'],
                    'slot': event['slot'],
                    'material_id': event['material_id'],
                    'colour': event['colour'],
                    'station': event['station'],
                    'missing': list(event['missing']),
                }
            if 'following_close_s' in event:
                raise ValueError(f'incomplete evidence before next pickup: {event["missing"]}')
            continue
        event['verified_s'] = max(event[key] for key in required)
        if event['verified_s'] > event.get('following_close_s', math.inf):
            raise ValueError('pickup before preceding placement was verified')
        verified.append(event)
    flat = [e['planar'] for e in verified if 'planar' in e]
    return dict(handoffs=len(verified), tray_deposits=sum(e['station'] == 'tray' for e in verified),
                field_lifts=sum(e['station'] == 'tray' and 'lift_s' in e for e in events),
                rough=sum(e['station'] == 'rough' for e in verified),
                staging=sum(e['station'] == 'staging' for e in verified),
                stacks=sum('stack_verified_s' in e for e in verified),
                planar_count=len(flat), first_ring_estimate=sum(p['ring'] == 1 for p in flat),
                first_ring_all_samples=sum(e.get('peak_error_mm', math.inf) < 1.5 for e in verified),
                 planar_points_estimate=sum(p['points'] for p in flat),
                 first_missing=first_missing, official_total=None)


def replay(folder, cutoff=180.):
    """Return a strict physical ledger for a two-batch floor fixture at t <= cutoff."""
    if type(cutoff) not in (float, int) or not math.isfinite(cutoff) or cutoff <= 0:
        raise ValueError('cutoff must be positive and finite')
    folder = Path(folder)
    meta = json.loads((folder / 'run_meta.json').read_text(encoding='utf8'))
    if (meta['items'], meta['batches'], meta['destination']) != (3, 2, 'competition_floor'):
        raise ValueError('expected two batches of three, competition floor')
    task = competition_task(meta['task_code_fixture'])
    events = list(handoffs(task))
    _commands(folder, cutoff, events)
    previous = {}
    for i, event in enumerate(events):
        if event['mark'] is not None:
            group = 'roughing_slots' if event['station'] == 'rough' else 'staging_slots'
            event['target_number'] = task[group][event['batch']-1][event['slot']]
        if 'close_s' not in event:
            continue
        if i:
            events[i-1]['following_close_s'] = event['close_s']
        piece = event['material_id']
        if piece in previous:
            previous[piece]['next_grip_s'] = event['close_s']
        previous[piece] = event
    last = _contacts(folder, cutoff, events)
    _cargo(folder, cutoff, events)
    _stacks(folder, cutoff, events)
    summary = _summarize(events)
    return dict(run_id=meta['run_id'], scene_seed=meta['scene_seed'], task=task['text'],
                cutoff_s=cutoff, last=last, summary=summary, events=events,
                pixels=_pixels(folder, cutoff, task['text'], events),
                unverified=['official_time_limit_and_weights', 'optical_ring_visibility',
                            'lane_and_clearance', 'garage_containment_and_stop'])


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder', type=Path)
    parser.add_argument('--cutoff', type=float, default=180.)
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    try:
        report = replay(args.folder, args.cutoff)
        if args.output:
            with args.output.open('x', encoding='utf8') as stream:
                json.dump(report, stream, indent=2, allow_nan=False)
            del report['events']
        print(json.dumps(report, indent=2, allow_nan=False))
    except (OSError, ValueError, TypeError, KeyError, IndexError) as exc:
        parser.error(str(exc))
