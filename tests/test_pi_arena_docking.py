"""Offline scan, stow, individual working marks and two-batch inventory."""
import json
import math
from pathlib import Path
import tempfile
import unittest

from raspberry_pi.arena_navigation import ArenaNavigator
from raspberry_pi.mission_runtime import MissionNavigationError, WheelPoseTracker, run_logged_task
from raspberry_pi.task_ledger_batch import audit_file
from simulation.webots.mecanum.lx01_timed_replay import pi_ledger_window
from tests.test_pi_arena_transfer import ArenaBench, RAW, TimedInventory
from tests.test_pi_logged_e2e import FIRST, SECOND, Inventory


class DockBench(ArenaBench):
    continuous_turns = False
    navigator_type = ArenaNavigator

    def __init__(self, traction=.996, fault=None, code=SECOND):
        super().__init__(RAW, traction)
        self.fault = fault
        self.deployed = False
        self.docks = []
        self.code = code
        self.inventory = TimedInventory(self) if code == SECOND else Inventory(self)

    def scan(self, station):
        self.deployed = True
        return super().scan(station)

    def stow(self):
        if self.deployed and self.fault == 'stuck_head':
            return False
        self.deployed = False
        return True

    def observe_mark(self, station, ring):
        if self.deployed or any(self.rpm):
            raise AssertionError('mark read before stopped and stowed')
        if self.fault == 'missing' and len(self.docks) == 4:
            return None
        if station == 'raw':
            mark = self.layout.raw_material_center
            goal = (0., .9705, math.pi)
        elif station == 'roughing':
            mark = self.layout.roughing_placements[ring-1]
            goal = (mark[0], -.88, math.pi/2)
            if self.fault == 'wrong_ring':
                mark = self.layout.roughing_placements[ring % 3]
        else:
            mark = self.layout.staging_placements[ring-1]
            goal = (-.88, mark[1], 0.)
        x, y, yaw = self.pose
        self.docks.append((station, ring, self.ms, math.dist(goal[:2], (x, y)),
                           abs(math.remainder(goal[2]-yaw, math.tau))))
        c, s = math.cos(yaw), math.sin(yaw)
        dx, dy = mark[0]-x, mark[1]-y
        return round(c*dx+s*dy, 4), round(c*dy-s*dx, 4), self.heading()

    def run(self, path):
        self.tracker = WheelPoseTracker(RAW, heading=self.heading)
        nav = self.navigator_type(self.planner, self.tracker, self.link,
                             parked_fix=self.localize, arrival_confirm=self.observe_station,
                             travel_ready=self.stow, observe_mark=self.observe_mark, gain=3.5,
                             continuous_turns=self.continuous_turns)
        run_logged_task(nav, self.inventory.driver(), self.code, path, clock=self.clock,
                        prepare_next_batch=lambda task, index: self.inventory.raw == {7, 8, 9}
                        and all(len(stack) == 1 for stack in self.inventory.stacks))


class DockingTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.path = Path(tmp.name) / 'dock.jsonl'

    def test_two_batches_work_at_the_assigned_marks(self):
        port = DockBench()
        port.run(self.path)
        self.assertTrue(port.check_sweep())
        self.assertEqual([a[0] for a in port.arrivals], ['raw', 'roughing', 'staging']*2)
        self.assertEqual([d[1] for d in port.docks],
                         [None]*3 + [3, 1, 2]*3 + [None]*3 + [2, 3, 1]*2 + [2, 1, 3])
        self.assertLessEqual(max(d[3] for d in port.docks), .005)
        self.assertLessEqual(max(d[4] for d in port.docks), .010)
        self.assertEqual(port.inventory.stacks, [[1, 7], [3, 9], [2, 8]])
        self.assertEqual(port.inventory.tray + port.inventory.rough, [None]*6)
        self.assertEqual(audit_file(self.path)['confirmation_events'], 24)
        self.assertEqual(pi_ledger_window(self.path)['confirmation_events'], 12)

    def test_second_batch_uses_colour_not_roughing_order_at_staging(self):
        port = DockBench(code=FIRST)
        port.run(self.path)
        self.assertTrue(port.check_sweep())
        self.assertEqual(port.inventory.picks, [1, 2, 3, 9, 8, 7])
        self.assertEqual([d[1] for d in port.docks[-9:]], [2, 3, 1]*2 + [2, 1, 3])
        self.assertEqual(port.inventory.stacks, [[2, 8], [3, 9], [1, 7]])
        self.assertEqual(audit_file(self.path)['status'], 'complete')

    def test_south_turn_keeps_clearance_with_short_travel(self):
        port = DockBench(.99)
        port.run(self.path)
        self.assertTrue(port.check_sweep())
        self.assertEqual(audit_file(self.path)['status'], 'complete')

    def test_continuous_turns_need_explicit_boolean(self):
        port = DockBench()
        port.continuous_turns = 'false'
        with self.assertRaisesRegex(ValueError, 'invalid_continuous_turns'):
            port.run(self.path)
        self.assertFalse(port.commands or port.arrivals)

    def test_continuous_turns_save_sessions_not_station_checks(self):
        baseline = DockBench(.99)
        baseline.run(self.path.with_name('baseline.jsonl'))
        port = DockBench(.99)
        port.continuous_turns = True
        port.run(self.path)
        self.assertEqual(port.resets, baseline.resets-6)
        self.assertEqual(port.scans, baseline.scans)
        self.assertEqual([a[0] for a in port.arrivals], ['raw', 'roughing', 'staging']*2)
        self.assertEqual([d[:2] for d in port.docks], [d[:2] for d in baseline.docks])
        self.assertTrue(port.check_sweep())
        self.assertFalse(any(port.rpm))
        self.assertLessEqual(max(d[3] for d in port.docks), .005)
        self.assertLessEqual(max(d[4] for d in port.docks), .010)
        self.assertEqual(port.inventory.stacks, baseline.inventory.stacks)
        self.assertEqual(audit_file(self.path)['status'], 'complete')
        self.assertLess(port.ms, baseline.ms)

    def test_stow_and_work_observations_gate_the_mechanism(self):
        for fault, reason, count in [('stuck_head', 'travel_stow_unconfirmed', 0),
                                     ('wrong_ring', 'work_pose_unconfirmed:roughing:3', 3),
                                     ('missing', 'work_mark_missing:roughing:1', 4)]:
            with self.subTest(fault=fault):
                port = DockBench(fault=fault)
                with self.assertRaisesRegex(MissionNavigationError, reason):
                    port.run(self.path)
                self.assertFalse(any(port.rpm))
                self.assertEqual(len(port.inventory.completed_ms), count)
                self.assertEqual(audit_file(self.path)['confirmation_events'], count)
                last = json.loads(self.path.read_text().splitlines()[-1])
                self.assertEqual(last['station'], 'roughing' if count else 'raw')
                if fault == 'stuck_head':
                    self.assertFalse(port.commands)
