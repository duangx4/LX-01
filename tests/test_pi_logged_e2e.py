import json
import math
from pathlib import Path
import tempfile
import unittest

from raspberry_pi.mission_runtime import (
    CallbackMissionMechanism, MissionNavigationError, run_logged_task,
)
from raspberry_pi.task_ledger_batch import audit_file
from raspberry_pi.station_lidar_match import ParkedStationCheck
from tests.pi_motion_bench import WheelBench
from tests.test_station_lidar_match import scan_circles


FIRST = '123+312+321+231'
SECOND = '213+312+312+231'


class ScanBench(WheelBench):
    rim = {'name': 'bench_rim', 'center_m': (.45, .25), 'radius_m': .15}

    def __init__(self, fault=None):
        super().__init__(fault)
        self.scans = 0
        self.check = ParkedStationCheck(self.scan, (0., 0., 0.), [self.rim],
                                        clock=lambda: self.ms / 1000)

    def scan(self, station):
        self.sleep(.1)
        self.scans += 1
        x, y, yaw = self.pose
        c, s = math.cos(yaw), math.sin(yaw)
        dx, dy = self.rim['center_m'][0]-x, self.rim['center_m'][1]-y
        centre = (c*dx+s*dy, -s*dx+c*dy)
        points = scan_circles([(centre, self.rim['radius_m'])])
        return self.ms / 1000, points, yaw + (self.scans % 3 - 1)*.0002

    def observe_station(self, station, target):
        if not self.check(station, target):
            return False
        self.arrivals.append((station, self.ms, self.pose))
        return True


class Inventory:
    """Physical IDs 1..6 and 7..12, independent of mission events and ring mapping."""
    def __init__(self, port, fault=None):
        self.port = port
        self.fault = fault
        self.raw = {1, 2, 3, 7, 8, 9}
        self.tray = [None] * 3
        self.rough = [None] * 3
        self.stacks = [[], [], []]
        self.picks = []
        self.placements = []

    def driver(self):
        return CallbackMissionMechanism(self.load, self.place, self.recover, self.stack, self.confirm)

    def at(self, station):
        return self.port.arrivals[-1][0] == station and not any(self.port.rpm)

    def load(self, tray, colour):
        if not self.at('raw') or self.tray[tray] is not None:
            return False
        piece = colour if colour in self.raw else colour + 6
        if self.fault == 'miss' and piece == 9:
            return None
        self.raw.remove(piece)
        self.tray[tray] = piece
        self.picks.append(piece)
        return True

    def confirm(self, state, order):
        station = 'raw' if state == 'batch_loaded' else 'roughing'
        return self.at(station) and [(piece-1) % 6 + 1 for piece in self.tray] == order

    def place(self, tray, colour, ring):
        piece = self.tray[tray]
        if self.fault == 'ring3' and piece > 6 and ring == 3:
            return False
        if not self.at('roughing') or self.rough[ring-1] or (piece-1) % 6 + 1 != colour:
            return False
        self.rough[ring-1], self.tray[tray] = piece, None
        self.placements.append((piece, ring))
        return True

    def recover(self, tray, colour, ring):
        piece = self.rough[ring-1]
        if not self.at('roughing') or self.tray[tray] or (piece-1) % 6 + 1 != colour:
            return False
        self.tray[tray], self.rough[ring-1] = piece, None
        return True

    def stack(self, tray, colour, ring):
        stack = self.stacks[ring-1]
        piece = self.tray[tray]
        if not self.at('staging') or piece != colour + 6*len(stack) or stack not in ([], [colour]):
            return False
        stack.append(piece)
        self.tray[tray] = None
        return True


class PiLoggedMissionE2ETests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.path = Path(tmp.name) / 'mission.jsonl'

    def rows(self):
        return [json.loads(line) for line in self.path.read_text(encoding='utf-8').splitlines()]

    def test_six_arrivals_and_independent_two_layer_inventory(self):
        for code, picks, stacks in [(FIRST, [1, 2, 3, 9, 8, 7], [[2, 8], [3, 9], [1, 7]]),
                                    (SECOND, [2, 1, 3, 9, 7, 8], [[1, 7], [3, 9], [2, 8]])]:
            with self.subTest(code=code):
                port = ScanBench('disturbed')
                inventory = Inventory(port)

                def refill(task, index):
                    return (index == 1 and inventory.raw == {7, 8, 9} and
                            inventory.stacks == [s[:1] for s in stacks])

                result = run_logged_task(port.navigator(), inventory.driver(), code, self.path,
                                         prepare_next_batch=refill)
                self.assertEqual([a[0] for a in port.arrivals], ['raw', 'roughing', 'staging']*2)
                self.assertEqual(port.scans, 18)
                self.assertFalse(inventory.raw)
                self.assertEqual(inventory.tray + inventory.rough, [None]*6)
                self.assertEqual(inventory.picks, picks)
                self.assertEqual(inventory.placements, list(zip(picks, [3, 1, 2, 2, 3, 1])))
                self.assertEqual(inventory.stacks, stacks)
                rows = self.rows()
                self.assertEqual([r['ring'] for r in rows if r['state'] == 'staging_confirmed'
                                  and r['batch'] == 2], [2, 1, 3])
                self.assertEqual(sum(r['state'] == 'batch_refill_confirmed' for r in rows), 1)
                self.assertEqual(result['ledger'], {'status': 'complete', 'confirmed': 24})
                audit = audit_file(self.path)
                self.assertEqual((audit['status'], audit['confirmation_events']), ('complete', 24))

    def test_second_batch_failures_preserve_only_confirmed_inventory(self):
        def refuse(task, index):
            raise RuntimeError('referee not ready')

        for fault, refill, reason, visits, confirmed in [
            ('refill', lambda task, index: False, 'batch_refill_unconfirmed', 3, 12),
            ('refill', refuse, 'referee not ready', 3, 12),
            ('miss', None, 'load_raw_unconfirmed', 4, 12),
            ('ring3', None, 'place_roughing_unconfirmed', 5, 16),
        ]:
            with self.subTest(reason=reason):
                port = WheelBench()
                inventory = Inventory(port, fault)
                with self.assertRaisesRegex(RuntimeError, reason):
                    run_logged_task(port.navigator(), inventory.driver(), SECOND, self.path,
                                    prepare_next_batch=refill)
                failure = self.rows()[-1]
                self.assertEqual((failure['state'], failure['batch'], failure['failure']),
                                 ('failure', 2, reason))
                self.assertEqual(failure['station'], 'roughing' if fault == 'ring3' else 'raw')
                self.assertNotIn('batch_refill_confirmed', [r['state'] for r in self.rows()])
                self.assertEqual(len(port.arrivals), visits)
                self.assertEqual(inventory.stacks, [[1], [3], [2]])
                if fault == 'ring3':
                    self.assertEqual(inventory.rough, [None, 9, None])
                    self.assertEqual(inventory.tray, [None, 7, 8])
                else:
                    self.assertEqual(inventory.raw, {7, 8, 9})
                    self.assertEqual(inventory.picks, [2, 1, 3])
                audit = audit_file(self.path)
                self.assertEqual((audit['status'], audit['confirmation_events']), ('unknown', confirmed))
                missing = audit['first_missing']
                self.assertEqual((missing['batch'], missing['item'], missing['color'], missing['slot']),
                                 (2, 1, 1, 3) if fault == 'ring3' else (2, 0, 3, 0))

    def test_station_veto_records_station_and_no_pick(self):
        port = ScanBench('slip')
        inventory = Inventory(port)
        with self.assertRaisesRegex(MissionNavigationError, 'arrival_unconfirmed:raw'):
            run_logged_task(port.navigator(), inventory.driver(), FIRST, self.path)
        self.assertEqual(self.rows()[-1]['station'], 'raw')
        self.assertEqual(port.scans, 1)
        self.assertFalse(inventory.picks)
        self.assertEqual(audit_file(self.path)['confirmation_events'], 0)


if __name__ == '__main__':
    unittest.main()
