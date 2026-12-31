"""Offline roughing access strokes outside the archived close-to-confirm clock."""
import math

from tests.pi_arm_timing import HOME, RUN, phases


ROUGH = tuple(i for i in range(24) if 3 <= i % 12 < 9)


def _open(q):
    return abs(q['arm_grip']-.16) <= .002 and abs(q['right_follower']+.16) <= .002


def _vertical(span, descending):
    name, start, stop, before, after = span
    top, bottom = (before, after) if descending else (after, before)
    if not (stop > start and _open(before) and _open(after)
            and abs(before['arm_reach']-after['arm_reach']) < .00006
            and abs(before['arm_yaw']-after['arm_yaw']) < .001
            and abs(before['tray_yaw']-after['tray_yaw']) < .001
            and abs(HOME[2]+top['arm_lift']-.190) < .001
            and .045 < top['arm_lift']-bottom['arm_lift'] < .140):
        raise ValueError(f'unconfirmed empty stroke: {name}')
    return HOME[2]+bottom['arm_lift']


def access(action, down, release, withdraw):
    """Only the part of jaw opening strictly after verification is extra."""
    i = action['index']
    placing = i % 12 < 6
    root = f'b{i//12+1}_rough_{"place" if placing else "recover"}_{i%3+1}'
    target = root if placing else f'tray_{i%3+1}'
    end = action['verified_ms']
    if (i not in ROUGH or action['slot'] != i % 3 or down[2] != action['close_ms']
            or down[0] != root+('_from_tray_down' if placing else '_from_floor_down')
            or release[0] != target+('_release' if placing else '_open')
            or withdraw[0] != target+'_withdraw' or release[2] != withdraw[1]
            or not release[1] < end < release[2] or not _open(release[4])
            or release[4] != withdraw[3]):
        raise ValueError('wrong access phase')
    entry_z = _vertical(down, True)
    exit_z = _vertical(withdraw, False)
    tray, floor = (entry_z, exit_z) if placing else (exit_z, entry_z)
    if not (math.isclose(tray, .140, abs_tol=.002) and math.isclose(floor, .058, abs_tol=.002)):
        raise ValueError('wrong pickup or release height')
    return dict(index=i, down_ms=down[2]-down[1], tail_ms=release[2]-end,
                withdraw_ms=withdraw[2]-withdraw[1], entry_z=entry_z, exit_z=exit_z)


def archived_access(actions, run=RUN):
    spans = list(phases(run/'mobile_trace.jsonl'))
    result = {}
    for i in ROUGH:
        action = actions[i]
        if action['index'] != i:
            raise ValueError('wrong archive order')
        down, = (s for s in spans if s[2] == action['close_ms'])
        j, = (j for j, s in enumerate(spans) if s[1] <= action['verified_ms'] < s[2])
        result[i] = access(action, down, spans[j], spans[j+1])
    return result


def charge_access(plan, strokes):
    i = plan['index']
    if 'empty' in plan or i not in strokes or strokes[i]['index'] != i:
        raise ValueError('duplicate or missing empty stroke')
    stroke = strokes[i]
    plan['empty'] = stroke
    plan['entry']['ms'] += stroke['down_ms']
    plan['exit']['ms'] += stroke['tail_ms']+stroke['withdraw_ms']
