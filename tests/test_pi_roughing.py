from dataclasses import replace
import json
import math
from pathlib import Path
import tempfile
import unittest

from raspberry_pi.mission_runtime import MissionMechanismError
from raspberry_pi.task_ledger_batch import audit_file
from simulation.webots.arena.layout import Obstacle, assert_obstacles_legal
from simulation.webots.mecanum.lx01_timed_replay import pi_ledger_window
from tests.pi_roughing_bench import FeedbackBench


class SinglePieceTests(unittest.TestCase):
    def setUp(self):
        self.port = FeedbackBench()
        self.inv = self.port.inventory
        self.arm = self.inv.arm
        self.driver = self.inv.driver()
        x, _ = self.port.layout.roughing_placements[2]
        self.port.pose = (x+.003, -.881, math.pi/2)
        self.port.arrivals.append(('roughing', 0, self.port.pose))
        self.inv.tray[0] = 2
        self.inv.completed_ms = [0]*3
        self.port.observe_mark('roughing', 3)

    def place(self):
        self.driver.place_roughing(0, 2, 3)

    def recover(self):
        self.port.observe_mark('roughing', 3)
        self.driver.recover_roughing(0, 2, 3)

    def inject(self, phase, change):
        sample = self.arm.sample

        def read():
            frame = sample()
            return change(frame) if self.arm.phase == phase else frame
        self.arm.sample = read

    def test_body_mark_compensates_park_error_and_delayed_support_costs_time(self):
        self.arm.touch_delay_ms = 40
        self.place()
        self.assertEqual(self.port.ms, 5416+40)
        self.assertEqual(self.inv.rough, [None, None, 2])
        self.assertLess(self.arm.landings[0][-1], 1.5)
        self.assertIsNone(self.inv.tray[0])
        self.recover()
        self.assertEqual(self.inv.tray, [2, None, None])
        self.assertEqual(self.inv.rough, [None]*3)
        self.assertEqual([op for op, _ in self.arm.commands],
                         ['close', 'lift', 'travel', 'lower', 'open']*2)

    def test_wrong_mark_or_stale_mark_does_not_close(self):
        self.port.observe_mark('roughing', 2)
        with self.assertRaisesRegex(MissionMechanismError, 'mark_missing'):
            self.place()
        self.port.observe_mark('roughing', 3)
        self.port.sleep(.004)
        with self.assertRaisesRegex(MissionMechanismError, 'mark_missing'):
            self.place()
        self.assertFalse(self.arm.commands)

    def test_no_grasp_on_wrong_tray_or_one_finger(self):
        for change in [dict(support=('tray', 1)), dict(jaws=1)]:
            with self.subTest(change=change):
                self.setUp()
                self.inject('close', lambda f: replace(f, **change))
                with self.assertRaisesRegex(MissionMechanismError, 'grasp_unconfirmed'):
                    self.place()
                self.assertEqual(self.inv.tray[0], 2)
                self.assertEqual([op for op, _ in self.arm.commands], ['close', 'hold'])

    def test_incomplete_support_or_grip_must_not_open(self):
        for phase, change, reason in [
                ('lift', lambda f: replace(f, rise_mm=34.9), 'lift_unconfirmed'),
                ('travel', lambda f: replace(f, jaws=1), 'travel_grip_lost'),
                ('lower', lambda f: replace(f, support=('ring', 2)), 'support_unconfirmed'),
                ('lower', lambda f: replace(f, bottom_gap_mm=1.1), 'support_unconfirmed'),
                ('lower', lambda f: f if f.ms % 20 else replace(f, support=None), 'support_unconfirmed'),
                ('lower', lambda f: replace(f, ms=f.ms-4), 'support_feedback_gap'),
                ('lower', lambda f: None, 'support_feedback_gap')]:
            with self.subTest(reason=reason):
                self.setUp()
                self.inject(phase, change)
                with self.assertRaisesRegex(MissionMechanismError, reason):
                    self.place()
                self.assertNotIn('open', [op for op, _ in self.arm.commands])
                self.assertEqual((self.arm.phase, self.arm.held), ('hold', 2))
                self.assertEqual(self.inv.rough + self.inv.tray, [None]*6)

    def test_release_needs_jaw_free_contact_and_landing(self):
        for change, reason in [(lambda f: replace(f, jaws=1), 'release_unconfirmed'),
                               (lambda f: replace(f, support=None), 'release_unconfirmed'),
                               (None, 'ring_landing_unconfirmed')]:
            with self.subTest(reason=reason):
                self.setUp()
                if change:
                    self.inject('open', change)
                else:
                    self.arm.observe_landing = lambda: None
                with self.assertRaisesRegex(MissionMechanismError, reason):
                    self.place()
                self.assertEqual(self.inv.rough[2], 2)
                self.assertEqual(len(self.inv.completed_ms), 3)

    def test_wrong_seat_before_open_holds_piece(self):
        self.place()
        self.inject('lower', lambda f: replace(f, support=('tray', 1)))
        with self.assertRaisesRegex(MissionMechanismError, 'support_unconfirmed'):
            self.recover()
        self.assertEqual(self.arm.held, 2)
        self.assertEqual(sum(op == 'open' for op, _ in self.arm.commands), 1)

    def test_reacquiring_shifted_piece_avoids_off_centre_recovery(self):
        for reacquire in [False, True]:
            with self.subTest(reacquire=reacquire):
                self.setUp()
                self.place()
                site = ('ring', 3)
                x, y = self.arm.ring_xy[site]
                self.arm.ring_xy[site] = (x, y+.0004)
                if reacquire:
                    self.recover()
                    self.assertLess(self.arm.landings[-1][-1], .25)
                else:
                    self.port.observe_piece = lambda ring, colour: self.port.ring_offset(ring)
                    self.driver = self.inv.driver()
                    with self.assertRaisesRegex(MissionMechanismError, 'tray_landing_unconfirmed'):
                        self.recover()
                    self.assertAlmostEqual(self.arm.landings[-1][-1], .54)
                    self.assertEqual(len(self.inv.completed_ms), 4)
                self.assertEqual(self.inv.tray[0], 2)

    def test_no_blind_recovery_with_missing_or_displaced_piece(self):
        self.place()
        for point, reason in [(None, 'piece_missing'), ((-.245, .02), 'piece_outside_ring')]:
            self.port.observe_piece = lambda ring, colour: point
            self.driver = self.inv.driver()
            with self.assertRaisesRegex(MissionMechanismError, reason):
                self.recover()
        self.assertEqual(self.inv.rough[2], 2)
        self.assertEqual(sum(op == 'close' for op, _ in self.arm.commands), 1)

    def test_landing_is_distinct_from_contact(self):
        for recover, change in [(False, dict(radial_mm=10.01)), (False, dict(height_mm=-1.01)),
                                (False, dict(tilt_deg=2.1)), (True, dict(radial_mm=.51)),
                                (True, dict(height_mm=.91)), (True, dict(tilt_deg=4.1)),
                                (True, dict(site=('tray', 2))), (True, dict(colour=3)),
                                (True, dict(ms=5416))]:
            with self.subTest(recover=recover, change=change):
                self.setUp()
                if recover:
                    self.place()
                observe = self.arm.observe_landing
                self.arm.observe_landing = lambda: replace(observe(), **change)
                with self.assertRaisesRegex(MissionMechanismError, 'landing_unconfirmed'):
                    self.recover() if recover else self.place()
                self.assertEqual(len(self.inv.completed_ms), 4 if recover else 3)


class RoughingMissionTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.path = Path(tmp.name) / 'roughing.jsonl'

    def test_blocked_centre_uses_clear_perimeter_with_loaded_tray(self):
        port = FeedbackBench(.99)
        obstacles = (Obstacle(0, 0., 0., .025, .1, 42),)
        assert_obstacles_legal(port.layout, obstacles)
        port.layout.obstacles = obstacles
        port.circles[1:] = [(o.center, o.radius_m) for o in obstacles]
        port.run(self.path)
        start, end = port.inventory.completed_ms[2], port.arrivals[1][1]
        self.assertTrue(any(start < t < end and x < -.81 and abs(y) < .01
                            for t, _, (x, y, _) in port.commands))
        self.assertTrue(port.check_sweep())
        self.assertEqual(port.inventory.stacks, [[1, 7], [3, 9], [2, 8]])
        self.assertEqual(audit_file(self.path)['status'], 'complete')

    def test_east_bypass_when_west_exit_is_unavailable(self):
        port = FeedbackBench(.99)
        obstacle = Obstacle(0, 0., 0., .025, .1, 42)
        port.layout.obstacles = (obstacle,)
        port.circles[1:] = [(obstacle.center, obstacle.radius_m)]
        allowed = port.planner.edge_allowed

        def west_closed(a, b):
            if a[1] > .9 and b[0] < -.8:
                return False
            return allowed(a, b)

        port.planner.edge_allowed = west_closed
        port.run(self.path)
        start, end = port.inventory.completed_ms[2], port.arrivals[1][1]
        self.assertTrue(any(start < t < end and x > .81 and abs(y) < .01
                            for t, _, (x, y, _) in port.commands))
        self.assertTrue(port.check_sweep())
        self.assertEqual(audit_file(self.path)['status'], 'complete')

    def test_missing_observation_stops_the_actual_batch(self):
        for fail_at, confirmed, batch in [(3, 3, 1), (6, 6, 1), (16, 16, 2)]:
            with self.subTest(fail_at=fail_at):
                port = FeedbackBench()
                inv = port.inventory
                observe = inv.arm.observe_landing
                inv.arm.observe_landing = lambda: None if len(inv.completed_ms) == fail_at else observe()
                with self.assertRaisesRegex(MissionMechanismError, 'landing_unconfirmed'):
                    port.run(self.path)
                last = json.loads(self.path.read_text().splitlines()[-1])
                self.assertEqual((last['batch'], last['station']), (batch, 'roughing'))
                audit = audit_file(self.path)
                self.assertEqual((audit['status'], audit['confirmation_events']), ('unknown', confirmed))
                self.assertEqual(len(inv.completed_ms), fail_at)
                self.assertFalse(any(port.rpm))

    def test_two_batches_with_feedback_and_independent_sweep(self):
        for traction in [.996, .99]:
            with self.subTest(traction=traction):
                port = FeedbackBench(traction)
                port.run(self.path)
                inv = port.inventory
                self.assertTrue(port.check_sweep())
                self.assertEqual(inv.placements, list(zip([2, 1, 3, 9, 7, 8], [3, 1, 2, 2, 3, 1])))
                self.assertEqual(inv.stacks, [[1, 7], [3, 9], [2, 8]])
                self.assertEqual(inv.tray + inv.rough, [None]*6)
                self.assertEqual(len(inv.arm.landings), 24)
                self.assertEqual(len(inv.arm.stack_samples), 450)
                self.assertEqual(inv.picks, [2, 1, 3, 9, 7, 8])
                self.assertFalse(inv.raw)
                for _, _, site, error in inv.arm.landings:
                    self.assertLess(error, .5 if site[0] == 'tray' else 1.5)
                self.assertEqual(audit_file(self.path)['confirmation_events'], 24)
                self.assertEqual(pi_ledger_window(self.path)['confirmation_events'], 12)
