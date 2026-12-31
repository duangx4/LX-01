"""Offline cruise profile isolation and closed-loop safety regressions."""
import math
import io
import json
from contextlib import redirect_stdout
from pathlib import Path
import tempfile
import unittest

from raspberry_pi.bridge_wire import decode
from raspberry_pi.mission_runtime import MissionMechanismError, MissionNavigationError, WheelPoseTracker
from raspberry_pi.wheel_feedback import WheelReport, body_increment
from simulation.webots.mecanum.raw_turntable import TurntableMotion
from tests.pi_cruise_bench import (CruiseBench, ObservedWindow, SPEEDS, _MemoryLink,
                                   allowed_profile, approach_limit, required_clearance)
from tests.pi_cruise_report import checked, profile_pairs, report
from tests.pi_motion_bench import PARAMS
from tests.pi_wrist_phases import mission
from tests.test_pi_logged_e2e import FIRST, SECOND


class CruiseTests(unittest.TestCase):
    def test_guarded_pair_is_complete_and_missing_runs_are_not_scored(self):
        with tempfile.TemporaryDirectory() as tmp, redirect_stdout(io.StringIO()):
            directory = Path(tmp)
            for rpm in (20, 45):
                port = CruiseBench(rpm, guarded=True, soft_stop=True)
                self.assertTrue(mission(directory, SECOND, 2.3, (8, 8), bench=port))
                if rpm == 20:
                    with self.assertRaisesRegex(ValueError, 'incomplete cruise matrix'):
                        list(report(directory, 1, (20, 45)))
            base, faster = report(directory, 1, (20, 45))
            self.assertEqual((base['passed'], faster['passed'], faster['pairs']), (1, 1, 1))
            self.assertGreater(faster['nav_saved_ms'], 50000)
            self.assertLess(faster['flat_mm'], 1.5)
            self.assertEqual(faster['at180'], {12: 1})

    def test_only_recent_motion_in_one_view_can_open_a_window(self):
        for time, view, colour, point in [(160, 2, 1, (.015, 0)), (160, 1, 2, (.015, 0)),
                                          (161, 1, 1, (.015, 0)), (160, 1, 1, (.0001, 0)),
                                          (160, 1, 1, None), (160, 1, 1, (.05, 0))]:
            with self.subTest(time=time, view=view, colour=colour, point=point):
                gate = ObservedWindow(11500)
                gate.observe(0, 1, 1, (0., 0.))
                gate.observe(time, view, colour, point)
                self.assertFalse(gate.can_aim(1000) or gate.can_close(2000))
        gate = ObservedWindow(11500)
        gate.observe(0, 1, 1, (0., 0.))
        gate.observe(100, 1, 1, (.015, 0.))
        gate.observe(200, 1, 1, (0., 0.))
        self.assertFalse(gate.can_aim(1000))
        gate = ObservedWindow(11500)
        gate.observe(0, 1, 1, (-.010, 0.))
        gate.observe(100, 1, 1, (0., 0.))
        gate.observe(260, 1, 1, (.015, 0.))
        self.assertTrue(gate.can_aim(9999))
        self.assertFalse(gate.can_aim(10000))
        self.assertTrue(gate.can_close(11199))
        self.assertFalse(gate.can_close(11200))
        self.assertEqual(gate.authorizations, [(100, 11199)])

    def route(self, rpm=45, *, extended=False):
        port = CruiseBench(rpm, extended=extended, guarded=extended, soft_stop=extended)
        port.pose = (0., .65, math.pi)
        port.trace = [port.pose]
        tracker = WheelPoseTracker(port.pose, heading=port.heading)
        nav = port.navigator_type(port.planner, tracker, port.link, parked_fix=port.localize,
                                  arrival_confirm=port.observe_station, travel_ready=port.stow,
                                  observe_mark=port.observe_mark, gain=3.5)
        nav.transit = True
        return port, nav

    def test_extended_requires_the_guarded_45_profile(self):
        with self.assertRaisesRegex(ValueError, 'shared motion'):
            CruiseBench(45, shared=True)
        for speed, guard, soft in ((60, True, True), (45, False, True), (45, True, False)):
            with self.assertRaisesRegex(ValueError, 'requires guarded'):
                CruiseBench(speed, extended=True, guarded=guard, soft_stop=soft)
        port, nav = self.route(extended=True)
        nav._approach((0., .64, math.pi))
        self.assertEqual(port.segments[-1]['rpm'], 20)
        self.assertFalse(nav.cruising)
        self.assertEqual(PARAMS['max_yaw_rad_s'], .5)

    def test_shared_motion_requires_two_consistent_steps_on_the_same_orbit(self):
        port = CruiseBench(45, guarded=True, soft_stop=True, extended=True, shared=True)
        gate = port.disc.pickup_window

        def xy(angle, radius=.1):
            return (gate.centre[0]+radius*math.cos(angle), gate.centre[1]+radius*math.sin(angle))

        for last in [(320, 2, 1, xy(.2)), (320, 1, 2, xy(.2)), (321, 1, 1, xy(.2)),
                     (320, 1, 1, None), (320, 1, 1, xy(.2, .11)), (320, 1, 1, xy(.1)),
                     (320, 1, 1, xy(.35)), (320, 1, 1, xy(0.)), (320, 1, 1, xy(.28))]:
            with self.subTest(last=last):
                gate._track(0, 1, 1, xy(0.))
                gate._track(160, 1, 1, xy(.1))
                gate._track(*last)
                self.assertFalse(gate.witnesses or gate.can_aim(400))
        gate._track(0, 1, 1, xy(-3.))
        gate._track(160, 1, 1, xy(-3.1))
        gate._track(320, 1, 1, xy(-3.2))
        self.assertEqual(gate.motion_ms, 160)
        self.assertEqual(len(gate.witnesses), 1)
        self.assertTrue(gate.can_aim(400))
        self.assertFalse(gate.can_aim(10060) or gate.can_close(11260))

    def test_unknown_or_short_dwell_never_inherits_the_twelve_second_fixture(self):
        for invalid in (True, -1, 11501, 8500.):
            with self.assertRaisesRegex(ValueError, 'invalid minimum dwell'):
                ObservedWindow(invalid)
        for limit in (None, 0, 8500):
            port = CruiseBench(45, guarded=True, soft_stop=True, extended=True, shared=True,
                               minimum_dwell_ms=limit)
            gate = port.disc.pickup_window
            gate.motion_ms = 13870
            self.assertEqual(gate.can_aim(14990), limit == 8500)
            self.assertFalse(gate.can_aim(21688) or gate.can_close(22876))
            self.assertFalse(gate.authorizations)

    def test_shared_motion_does_not_replace_missing_target(self):
        port = CruiseBench(45, guarded=True, soft_stop=True, extended=True, shared=True)
        port.pose = (0., .9705, math.pi)
        port.arrivals.append(('raw', 0, port.pose))
        port.inventory.raw.remove(1)
        port.observe_mark('raw', None)
        with self.assertRaisesRegex(MissionMechanismError, 'raw_stationary_target_timeout'):
            port.inventory.driver().load_raw(0, 1)
        self.assertTrue(port.disc.pickup_window.witnesses)
        self.assertFalse(port.inventory.arm.commands or port.inventory.completed_ms)

    def test_short_dwell_counterexample_and_conservative_bound(self):
        with tempfile.TemporaryDirectory() as tmp:
            for lower in (11500, 8500):
                port = CruiseBench(45, guarded=True, soft_stop=True, extended=True,
                                   shared=True, minimum_dwell_ms=lower)
                port.code, port.traction = FIRST, .993
                port.disc.motion = TurntableMotion(time_offset_s=14.6, stop_offset_rad=.02,
                                                    period_s=10., direction=-1, dwell_s=8.8)
                path = Path(tmp)/f'{lower}.jsonl'
                if lower == 11500:
                    with self.assertRaisesRegex(MissionMechanismError, 'grasp_unconfirmed'):
                        port.run(path)
                    self.assertEqual(port.inventory.tray, [1, None, None])
                    self.assertEqual([op for op, _ in port.inventory.arm.commands[-2:]], ['close', 'hold'])
                else:
                    port.run(path)
                    self.assertTrue(port.metrics()['checks'] and port.check_sweep())
                    self.assertEqual(len(port.inventory.completed_ms), 24)
                    self.assertGreater(port.disc.pickup_window.authorizations[1][1], 23000)

    def test_turn_and_ring_revocation_bound_corner_travel(self):
        port, nav = self.route(extended=True)
        with self.assertRaisesRegex(MissionNavigationError, 'outside_clearance'):
            nav._approach((0., .65, math.pi/2))
        self.assertFalse(port.commands or any(port.rpm))
        for kind in ('turn', 'ring'):
            with self.subTest(kind=kind):
                port, nav = self.route(extended=True)
                port.traction = 1.
                nav.transit = kind == 'turn'
                if kind == 'turn':
                    port.pose = nav.tracker.pose = nav.stations['raw']
                    port.trace = [port.pose]
                    target = nav.RAW_TURN
                else:
                    target = (0., .35, math.pi)
                allowed = port.planner.edge_allowed
                self.assertTrue(allowed(port.pose, target))
                port.planner.edge_allowed = lambda a, b: port.peak < 40 and allowed(a, b)
                stop = port._stop_wheels
                start = []

                def delayed_stop():
                    if any(port.rpm):
                        start.append(len(port.trace)-1)
                        port.sleep(.160)
                    stop()

                port._stop_wheels = delayed_stop
                with self.assertRaisesRegex(MissionNavigationError, 'outside_clearance'):
                    nav._approach(target)
                self.assertEqual(port.segments[-1]['kind'], kind)
                self.assertGreaterEqual(port.peak, 40)
                self.assertEqual(decode(port.writes[-1][1])['type'], 2)
                self.assertEqual(len(start), 1)
                port.sleep(1.)
                self.assertFalse(any(port.rpm) or port.inventory.arm.commands or nav.cruising)
                trace = port.trace[start[0]:]
                radius = math.hypot(PARAMS['length_m'], PARAMS['width_m'])/2
                travel = sum(math.dist(a[:2], b[:2])+radius*abs(a[2]-b[2])
                             for a, b in zip(trace, trace[1:]))
                self.assertGreater(travel, .04)
                self.assertLessEqual(travel+.010, required_clearance(45))
                self.assertTrue(port.check_sweep())

    def test_extended_pairs_keep_partial_pick_separate_from_batch_credit(self):
        with tempfile.TemporaryDirectory() as tmp, redirect_stdout(io.StringIO()):
            base, new = Path(tmp)/'base', Path(tmp)/'new'
            base.mkdir()
            new.mkdir()
            for directory in (base, new):
                port = CruiseBench(45, guarded=True, soft_stop=True, extended=directory == new)
                self.assertTrue(mission(directory, SECOND, 17.8, (8, 8), bench=port,
                                        traction=.993, period=10., direction=-1))
            (before, after), = profile_pairs([base], [new], 1)
            self.assertLess(after['ms'], before['ms'])
            self.assertLess(after['completed'][12], 180000)
            self.assertEqual((after['confirmed_180s'], after['ledger_180s']), (13, 12))
            with self.assertRaisesRegex(ValueError, 'incomplete profile'):
                profile_pairs([base], [new], 2)
            with self.assertRaisesRegex(ValueError, 'duplicate profile'):
                profile_pairs([base], [new, new], 1)
            path = next(new.glob('*.json'))
            after['completed'][12] -= 1
            path.write_text(json.dumps(after), encoding='utf8')
            with self.assertRaisesRegex(ValueError, 'ledger mismatch'):
                checked(path)

    def test_limits_are_isolated(self):
        with self.assertRaises(TypeError):
            _MemoryLink(object())
        for invalid in (True, 0, 19, 45., 101):
            with self.assertRaises(ValueError):
                CruiseBench(invalid)
        port, nav = self.route()
        nav.cruising = True
        link = port.link()
        guard = link._guard_type(0, None)
        a = WheelReport(1, 0, (0,)*4, (0,)*4, 0)
        b = WheelReport(2, 40, (1966,)*4, (0,)*4, 40)
        self.assertIsNone(body_increment(a, b, 40))
        self.assertIsNotNone(guard._increment(a, b, 40))
        self.assertIsNone(guard._increment(a, WheelReport(2, 40, (3000,)*4, (0,)*4, 40), 40))
        self.assertIsNone(guard._increment(a, b, 141))
        self.assertEqual(PARAMS['max_wheel_rad_s'], .079/.038)
        nav.cruising = False
        self.assertIsNone(port.link()._guard_type(0, None)._increment(a, b, 40))

    def test_cruise_brakes_before_stop_and_preserves_short_moves(self):
        self.assertLess(approach_limit(.05, 45), approach_limit(.5, 45))
        durations = []
        for rpm in (20, 45):
            port, nav = self.route(rpm)
            nav._approach((0., -.65, math.pi))
            durations.append(port.ms)
            self.assertEqual(port.peak, rpm)
            self.assertLess(port.stops[-1]['rpm'], 20)
            # Transit ends before the independent scan that corrects the 0.4% slip.
            self.assertLess(math.dist(nav.tracker.pose[:2], (0., -.65)), .0025)
            self.assertLess(math.dist(port.pose[:2], (0., -.65)), .020)
            self.assertFalse(any(port.rpm) or nav.cruising)
            nav._approach((0., -.55, math.pi))
            self.assertEqual(port.segments[-1]['rpm'], 20)
            self.assertLessEqual(port.slow_peak, 20)
            self.assertTrue(port.check_sweep())
        self.assertGreater(durations[0]-durations[1], 7000)

    def test_failure_sends_stop_without_teleporting_to_rest(self):
        for fault, reason in [('lost', 'stale'), ('jam', 'no_wheel_progress'),
                              ('rollback', 'arrival_drift_after_stop'), ('blocked', 'outside_clearance')]:
            with self.subTest(fault=fault):
                port, nav = self.route()
                port.fault = fault
                if fault == 'blocked':
                    port.planner.edge_allowed = lambda a, b: a[1] > .45
                with self.assertRaisesRegex(MissionNavigationError, reason):
                    nav._approach((0., -.65, math.pi))
                self.assertFalse(nav.cruising or port.arrivals or port.inventory.arm.commands)
                self.assertEqual(decode(port.writes[-1][1])['type'], 2)
                if fault == 'blocked':
                    self.assertGreater(port.peak, 20)
                    self.assertTrue(any(port.rpm))
                    port.sleep(1.)
                    self.assertGreater(port.stops[-1]['tail_mm'], 50)
                    self.assertFalse(any(port.rpm))

    def test_stopping_distance_reserves_latency_and_a_full_ramp(self):
        for invalid in (None, True, float('nan'), math.inf, -.1, .03):
            self.assertIsNone(allowed_profile(invalid))
        for rpm in SPEEDS:
            with self.subTest(rpm=rpm):
                limit = required_clearance(rpm)
                self.assertEqual(allowed_profile(limit), rpm)
                self.assertNotEqual(allowed_profile(limit-1e-6), rpm)
                port, nav = self.route(rpm)
                nav.soft_stop = True
                port.traction = 1.
                port.planner.edge_allowed = lambda a, b: a[1] > .10
                with self.assertRaisesRegex(MissionNavigationError, 'outside_clearance'):
                    nav._approach((0., -.65, math.pi))
                self.assertEqual(port.stops[-1]['rpm'], rpm)
                self.assertEqual(decode(port.writes[-1][1])['type'], 2)
                port.sleep(2.)
                self.assertFalse(any(port.rpm))
                tail = port.stops[-1]['tail_mm']/1000
                self.assertGreater(tail, .010)
                self.assertLessEqual(tail+.160*rpm*math.tau*.038/60+.010, limit+1e-9)

    def test_jam_and_telemetry_protection_at_cruise_speed(self):
        for fault, reason in [('lost', 'stale'), ('jam', 'no_wheel_progress')]:
            with self.subTest(fault=fault):
                port, nav = self.route(60)
                integrate = port._integrate

                def inject(turns, dt):
                    integrate(turns, dt)
                    if port.cap_ms >= 100:
                        port.fault = fault

                port._integrate = inject
                with self.assertRaisesRegex(MissionNavigationError, reason):
                    nav._approach((0., -.65, math.pi))
                self.assertEqual(port.peak, 60)
                self.assertGreaterEqual(port.cap_ms, 100)
                self.assertEqual(decode(port.writes[-1][1])['type'], 2)
                port.sleep(1.3)
                self.assertFalse(any(port.rpm) or port.arrivals or port.inventory.arm.commands)

    def test_delayed_stop_against_same_virtual_obstacle(self):
        clear_m = .130
        self.assertEqual(allowed_profile(clear_m), 45)
        for rpm in (45, 60):
            port, nav = self.route(rpm)
            port.traction = 1.
            port.planner.edge_allowed = lambda a, b: a[1] > .10
            stop = port._stop_wheels
            boundary = []

            def delayed_stop():
                if any(port.rpm):
                    # Obstacle appears 130 mm beyond the leading body edge.
                    boundary.append(port.pose[1]-PARAMS['width_m']/2-clear_m)
                    port.sleep(.160)
                stop()

            port._stop_wheels = delayed_stop
            with self.assertRaisesRegex(MissionNavigationError, 'outside_clearance'):
                nav._approach((0., -.65, math.pi))
            port.sleep(1.3)
            self.assertFalse(any(port.rpm))
            self.assertEqual(len(boundary), 1)
            remaining = min(p[1] for p in port.trace)-PARAMS['width_m']/2-boundary[0]
            if rpm == 45:
                self.assertGreaterEqual(remaining, .010)
            else:
                self.assertLess(remaining, 0.)  # Negative control: too fast for the same horizon.

    def test_holdout_failure_before_cruise_does_not_retry(self):
        port = CruiseBench(45)
        port.disc.motion = TurntableMotion(time_offset_s=9.4, stop_offset_rad=.02)
        with tempfile.TemporaryDirectory() as tmp:
            with self.assertRaisesRegex(MissionMechanismError, 'grasp_unconfirmed'):
                port.run(Path(tmp)/'early.jsonl')
        self.assertEqual([op for op, _ in port.inventory.arm.commands], ['aim', 'close', 'hold'])
        self.assertFalse(port.inventory.completed_ms or port.above_20_ms or any(port.rpm))

    def test_unknown_initial_dwell_waits_for_first_observed_rotation(self):
        port = CruiseBench(45, guarded=True)
        port.disc.motion = TurntableMotion(time_offset_s=9.4, stop_offset_rad=.02)
        port.pose = (0., .9705, math.pi)
        port.arrivals.append(('raw', 0, port.pose))
        port.sleep(8.68)
        port.observe_mark('raw', None)
        port.inventory.driver().load_raw(0, 2)
        observed, closed = port.disc.pickup_window.authorizations[0]
        self.assertGreater(observed, 10600-160)
        self.assertGreaterEqual(closed, 18600+640)
        self.assertLess(closed+260, 30600)
        self.assertEqual(port.inventory.picks, [2])
        self.assertEqual([op for op, _ in port.inventory.arm.commands].count('close'), 1)
