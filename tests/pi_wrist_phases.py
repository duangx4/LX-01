"""Offline phase sweep. Turntable time is visible only to the bench plant."""
import json
from pathlib import Path
import tempfile

from raspberry_pi.arena_navigation import ArenaNavigator
from raspberry_pi.mission_runtime import MissionMechanismError, MissionNavigationError
from raspberry_pi.task_ledger_batch import audit_file
from simulation.webots.mecanum.raw_turntable import TurntableMotion
from tests.pi_dwell import turntable
from tests.pi_wrist_bench import WristBench
from tests.test_pi_logged_e2e import FIRST, SECOND


def raw_batch(offset, threshold, order=(1, 2, 3)):
    port = WristBench()
    port.disc.motion = TurntableMotion(time_offset_s=offset, stop_offset_rad=.02)
    port.disc.switch_after = threshold
    port.pose = ArenaNavigator.RAW_PICK
    port.arrivals.append(('raw', 0, port.pose))
    inv = port.inventory
    driver = inv.driver()
    failure = None
    try:
        for tray, colour in enumerate(order):
            port.observe_mark('raw', None)
            driver.load_raw(tray, colour)
    except MissionMechanismError as exc:
        failure = str(exc)
    return dict(offset=offset, threshold=threshold, order=order, failure=failure, ms=port.ms,
                tray=inv.tray, completed=inv.completed_ms, waits=port.disc.waits,
                frames=len(port.disc.frames), switches=port.disc.switches, commands=inv.arm.commands)


def sweep(out, thresholds, offsets):
    for threshold in thresholds:
        rows = [raw_batch(offset, threshold) for offset in offsets]
        (out / f'raw-{threshold[0]}-{threshold[1]}.json').write_text(json.dumps(rows, indent=2), encoding='utf8')
        complete = [r for r in rows if not r['failure'] and r['tray'] == list(r['order'])]
        print(threshold, len(complete), 'of', len(rows), 'total ms', sum(r['ms'] for r in complete),
              'switches', sum(len(r['switches']) for r in complete),
              'failures', [(r['offset'], r['failure']) for r in rows if r not in complete], flush=True)


def mission(out, code, offset, threshold, *, continuous=False, traction=.996, bench=None,
            period=8., direction=1, dwells_ms=None):
    port = WristBench() if bench is None else bench
    port.code = code
    port.continuous_turns = continuous
    port.traction = traction
    port.disc.motion = turntable(offset, period, direction, dwells_ms)
    port.disc.switch_after = threshold
    stem = f'{code[:3]}-{offset}-{threshold[0]}-{threshold[1]}'
    if (period, direction) != (8., 1):
        stem += f'-period{period}-dir{direction}'
    if dwells_ms is not None:
        stem += '-dwell' + '_'.join(map(str, dwells_ms))
    if continuous:
        stem += '-continuous'
    if traction != .996:
        stem += f'-{traction}'
    if bench is not None:
        stem += '-' + bench.label
    ledger = out / (stem+'.jsonl')
    failure = None
    try:
        port.run(ledger)
    except (MissionMechanismError, MissionNavigationError) as exc:
        failure = str(exc)
    inv, arm = port.inventory, port.inventory.arm
    audit = audit_file(ledger)
    sweep_ok = port.check_sweep()
    flat = [row[-1] for row in arm.landings if row[2][0] in ('ring', 'staging')]
    upper = [row[-1] for row in arm.landings if row[2][0] == 'stack']
    layers = [s.offset_mm for s in arm.stack_samples]
    expected = [[2, 8], [3, 9], [1, 7]] if code == FIRST else [[1, 7], [3, 9], [2, 8]]
    valid = (failure is None and audit['status'] == 'complete' and audit['confirmation_events'] == 24
             and sweep_ok and not any(port.rpm) and not inv.raw and not arm.held
             and inv.rough+inv.tray == [None]*6 and inv.stacks == expected
             and len(inv.completed_ms) == len(arm.landings) == 24
             and (len(flat), len(upper), len(layers)) == (9, 3, 450)
             and max(flat+upper+layers) < 1.5)
    data = dict(code=code, offset=offset, threshold=threshold, valid=valid, failure=failure,
                ms=port.ms, audit=audit, sweep=sweep_ok, stacks=inv.stacks, landings=arm.landings,
                layers=layers, completed=inv.completed_ms, confirmed_180s=sum(t <= 180000 for t in inv.completed_ms),
                waits=port.disc.waits, switches=port.disc.switches, frames=len(port.disc.frames),
                picks=inv.picks, commands=arm.commands, records=port.records,
                continuous=continuous, traction=traction, sessions=port.resets,
                scans=port.scans, arrivals=port.arrivals, docks=port.docks)
    if dwells_ms is not None:
        data['dwells_ms'] = dwells_ms
    if bench is not None:
        data['experiment'] = bench.metrics()
        data['experiment'].update(period_s=period, direction=direction)
        valid = data['valid'] = valid and data['experiment']['checks']
    (out / (stem+'.json')).write_text(json.dumps(data, indent=2), encoding='utf8')
    print(stem, valid, port.ms, len(port.disc.switches), data['confirmed_180s'], failure, flush=True)
    return valid


def paired_missions(policies=((4, 4), (8, 8))):
    out = Path(tempfile.mkdtemp(prefix='pi-paired-', dir='logs'))
    print(out, flush=True)
    results = [mission(out, code, offset, policy) for offset in (2.3, 1, 7, 13, 19)
               for code in (FIRST, SECOND) for policy in policies]
    if not all(results):
        raise RuntimeError('incomplete_phase_sweep')


def paired_routes():
    out = Path(tempfile.mkdtemp(prefix='pi-routes-', dir='logs'))
    print(out, flush=True)
    cases = [(offset, .996) for offset in (2.3, 1, 7, 13, 19)] + [(2.3, .99)]
    results = [mission(out, code, offset, (8, 8), continuous=mode, traction=traction)
               for offset, traction in cases for code in (FIRST, SECOND) for mode in (False, True)]
    if not all(results):
        raise RuntimeError('incomplete_route_sweep')


if __name__ == '__main__':
    directory = Path(tempfile.mkdtemp(prefix='pi-phases-', dir='logs'))
    print(directory, flush=True)
    sweep(directory, ((4, 4), (1, 1), (2, 2), (8, 8), (1, 8), (2, 8)), range(0, 20, 2))
