"""Offline command reconstruction, tray exclusion and roughing confirmation guards."""
import json
import math
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from raspberry_pi.mission_runtime import MissionNavigationError, WheelPoseTracker
from tests.pi_arm_timing import (
    HOME, RAIL, REPORT, RUN, JointBench, Pace, ViewBench, audit, command_ms, floor_axes,
    margin_mm, phases, route, seat_xy, transfer_plan, view_plan)
from tests.test_pi_arena_transfer import TimedInventory

PACE = Pace(2.5, 4.)


def example():
    angle = -math.tau/3
    z = .190-HOME[2]
    start = (*floor_axes(seat_xy(1, angle)), z)
    goal = (*floor_axes((-.245, 0.)), z)
    stroke = dict(kind='over', q=start, goal=goal, measured=goal, tray_yaw=angle, command_ms=640)
    return dict(index=4, slot=1, total_ms=3160, strokes=[stroke])


def at_pair(bench):
    actions = [dict(index=i, total_ms=t) for i, t in
               enumerate(t for group in TimedInventory.durations for t in group)]
    actions[4] = example()
    port = bench(PACE, actions, paired=True)
    port.pose = (-.15, -.88, math.pi/2)
    port.tracker = WheelPoseTracker(port.pose, heading=port.heading)
    port.arrivals.append(('roughing', 0, port.pose))
    port.anchor = ('roughing', 1)
    port.inventory.completed_ms = [0]*4
    port.inventory.tray = [None, 1, 2]
    nav = port.navigator_type(port.planner, port.tracker, port.link, parked_fix=port.localize,
                              arrival_confirm=port.observe_station, travel_ready=port.stow,
                              observe_mark=port.observe_mark, gain=3.5)
    nav.plan.pop(0)
    return port, nav


class TimingTests(unittest.TestCase):
    def test_loaded_outer_turn_and_deadband(self):
        for pace, expected in ((PACE, 1320), (Pace(1., 1.), 2820)):
            self.assertEqual(command_ms((0., .045), (1.2194, .045), pace, loaded=True), expected)
        self.assertEqual(command_ms((0., 0.), (.00099, .000059), PACE, loaded=True), 0)
        self.assertGreater(command_ms((0., 0.), (.001, .00006), PACE, loaded=True), 0)

    def test_invalid_axes_and_pace(self):
        for a, b in ((0, 1), (1, -1), (math.inf, 1), (1, math.nan)):
            with self.assertRaises(ValueError):
                Pace(a, b)
        for q in ((math.nan, 0.), (0., .056), (3.15, 0.), (0., 0., .01)):
            with self.assertRaises(ValueError):
                command_ms((0.,)*len(q), q, PACE, loaded=True)

    def test_trace_requires_previous_sample_and_no_gaps(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder)/'trace.jsonl'
            for last in (.008, .012):
                rows = [dict(phase='a', t=.004, q=[1]), dict(phase='b', t=last, q=[2])]
                path.write_text(''.join(json.dumps(row)+'\n' for row in rows), encoding='utf8')
                if last == .008:
                    self.assertEqual(list(phases(path))[-1], ('b', 4, 8, [1], [2]))
                else:
                    with self.assertRaisesRegex(ValueError, 'sample gap'):
                        list(phases(path))

    @unittest.skipUnless(REPORT.exists() and (RUN/'mobile_trace.jsonl').exists()
                         and (RUN/'mobile_actuators.jsonl').exists(), 'local seed 42 archive required')
    def test_reconstruct_recorded_commands(self):
        pace, actions, totals = audit()
        self.assertEqual(pace, PACE)
        self.assertEqual(sum(totals.values()), 94880)
        strokes = [s for a in actions for s in a['strokes'] if 'command_ms' in s]
        self.assertEqual(len(strokes), 87)
        self.assertEqual(sum(s['predicted_ms'] for s in strokes), 67580)
        self.assertTrue(all(s['predicted_ms'] == s['command_ms'] for s in strokes))
        JointBench(pace, actions, paired=False)

    def test_mid_arc_obstruction_requires_detour(self):
        a, b = (-.6, -.06), (.6, -.06)
        obstacle = [tuple(h-.06*r for h, r in zip(HOME, RAIL))]
        self.assertGreater(min(margin_mm(q, q, obstacle) for q in (a, b)), 2.)
        self.assertLess(margin_mm(a, b, obstacle), 0.)
        path = route(a, b, obstacle, PACE, loaded=True)['path']
        self.assertGreater(len(path), 2)
        for u, v in zip(path, path[1:]):
            self.assertGreaterEqual(margin_mm(u, v, obstacle), 2.)

    def test_no_motion_does_not_bypass_clearance(self):
        for goal in ((0., 0.), (1., 0.)):
            with self.assertRaisesRegex(ValueError, 'no clear'):
                route((0., 0.), goal, [HOME[:2]], PACE, loaded=True)
        with self.assertRaises(ValueError):
            route((0., 0.), (1., 0.), [(math.nan, 0.)], PACE, loaded=True)
        with self.assertRaisesRegex(ValueError, 'horizontal'):
            route((0., 0., 0.), (1., 0., -.01), [], PACE, loaded=True)

    def test_same_endpoints_serial_and_simultaneous(self):
        serial, coupled = [transfer_plan(example(), (-.245, -.15), PACE, coupled=allow)
                           for allow in (False, True)]
        for leg in ('loaded', 'entry', 'exit'):
            for end in (0, -1):
                self.assertEqual(serial[leg]['path'][end], coupled[leg]['path'][end])
            for a, b in zip(serial[leg]['path'], serial[leg]['path'][1:]):
                self.assertTrue(a[0] == b[0] or a[1] == b[1])
            self.assertGreaterEqual(coupled[leg]['margin_mm'], 2.)
        self.assertLess(coupled['loaded']['ms'], serial['loaded']['ms'])
        self.assertEqual(coupled['delta_ms'], coupled['loaded']['ms']-640)

    def test_height_and_seat_must_match(self):
        for key, value in (('measured', (0., 0., -.07)), ('q', (0., 0., .190-HOME[2])),
                           ('tray_yaw', math.nan)):
            action = example()
            action['strokes'][0][key] = value
            with self.assertRaises(ValueError):
                transfer_plan(action, (-.245, 0.), PACE)

    def test_blocked_plan_discards_the_observation(self):
        port, nav = at_pair(JointBench)
        with patch('tests.pi_arm_timing.route', side_effect=ValueError('blocked')):
            with self.assertRaisesRegex(MissionNavigationError, 'arm_path_unconfirmed'):
                nav.dock('roughing', 1)
        self.assertIsNone(port.take_roughing_site(1))
        self.assertFalse(port.routes or port.inventory.arm.commands)
        self.assertEqual(port.inventory.durations[1][1], 3160)

    def test_occupied_views_require_different_index_angle(self):
        with self.assertRaisesRegex(ValueError, 'no clear'):
            view_plan(4, 0., PACE, angle=-math.tau/3)
        for i in range(3, 9):
            for left in (0., -.15):
                plan = view_plan(i, left, PACE)
                self.assertEqual(len(plan['occupied']), 6-i if i < 6 else i-6)
                self.assertGreater(plan['ready_margin_mm'], 2.)
                self.assertEqual(plan['first']['path'][-1], plan['second']['path'][0])
                self.assertLessEqual(plan['second']['ms']+80, 600)

    def test_entry_after_views_and_exit_after_confirmation_exactly_once(self):
        port, nav = at_pair(ViewBench)
        nav.dock('roughing', 1)
        plan = port.routes[0]
        self.assertEqual(plan['exposure']['second']['path'][-1], plan['entry']['path'][0])
        port.inventory.driver().place_roughing(1, 1, 1)
        self.assertEqual(port.inventory.arm.commands[0], ('close', port.records[0]['captured_ms']
                                                         + plan['entry']['ms']))
        self.assertEqual(port.ms-port.inventory.arm.commands[0][1], 3160+plan['delta_ms'])
        done = port.ms
        port.withdraw()
        port.withdraw()
        self.assertEqual(port.ms-done, plan['exit']['ms'])
        self.assertEqual(port.exits, [4])
        self.assertEqual(TimedInventory.durations[1][1], 3160)

    def test_unconfirmed_item_cannot_withdraw(self):
        port, nav = at_pair(ViewBench)
        nav.dock('roughing', 1)
        self.assertIsNotNone(port.take_roughing_site(1))
        with self.assertRaisesRegex(MissionNavigationError, 'withdraw_unconfirmed'):
            port.withdraw()
        self.assertFalse(port.exits)
