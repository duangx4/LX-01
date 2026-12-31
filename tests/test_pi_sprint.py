"""Regression checks for the in-memory acceleration study."""
import io
import math
from contextlib import redirect_stdout
from pathlib import Path
import tempfile
import unittest

from raspberry_pi.bridge_wire import decode, encode_motion
from raspberry_pi.mission_runtime import MissionNavigationError, WheelPoseTracker
from raspberry_pi.wheel_feedback import WheelReport
from tests.pi_cruise_bench import CruiseBench, required_clearance
from tests.pi_motion_bench import WheelBench
from tests.pi_sprint_bench import EarlyBrakeBench, SprintBench, align_counts, pairs, straight_bounds
from tests.pi_wrist_phases import mission
from tests.test_pi_logged_e2e import SECOND


def route(rpm, *, early=False):
    port = EarlyBrakeBench() if early else SprintBench(rpm)
    port.pose = (0., .65, math.pi)
    port.trace = [port.pose]
    nav = port.navigator_type(port.planner, WheelPoseTracker(port.pose, heading=port.heading),
                              port.link, parked_fix=port.localize, arrival_confirm=port.observe_station,
                              travel_ready=port.stow, observe_mark=port.observe_mark)
    nav.transit = True
    return port, nav


class SprintTests(unittest.TestCase):
    def test_early_braking_at_known_zone_boundary(self):
        for traction in (1., .99):
            times = []
            for rpm, early in ((80, False), (120, False), (120, True)):
                for blocked in (False, True):
                    with self.subTest(traction=traction, rpm=rpm, early=early, blocked=blocked):
                        port, nav = route(rpm, early=early)
                        port.pose = nav.tracker.pose = nav.RAW_PICK
                        port.trace = [port.pose]
                        port.traction = traction
                        target = (0., -.825, math.pi)
                        if blocked:
                            allowed = port.planner.edge_allowed
                            port.planner.edge_allowed = lambda a, b: port.pose[1]+.825 > .40 and allowed(a, b)
                            stop = port._stop_wheels

                            def delayed_stop():
                                if any(port.rpm):
                                    port.sleep(.160)
                                stop()

                            port._stop_wheels = delayed_stop
                            with self.assertRaisesRegex(MissionNavigationError, 'outside_clearance'):
                                nav._approach(target)
                            port.sleep(1.)
                            # Include the time to the next check after crossing.
                            travel = -.425 - port.pose[1]
                            if rpm == 120 and not early:
                                self.assertGreater(travel, .130)
                            else:
                                self.assertLess(travel+.010, .130)
                        else:
                            nav._approach(target)
                            times.append(port.ms)
                            self.assertLess(math.dist(port.pose[:2], target[:2]), .020)
                        self.assertEqual(port.peak, rpm)
                        if early:
                            self.assertLessEqual(port.segments[0]['zone_peak'], 80)
                        self.assertFalse(any(port.rpm) or port.inventory.arm.commands)
            self.assertLess(times[1], times[2])
            self.assertLess(times[2], times[0])

    def test_isolated_limits_and_bounds(self):
        self.assertEqual(WheelBench.rpm_per_tick, 1)
        self.assertAlmostEqual(straight_bounds(45, 1)[1], required_clearance(45))
        self.assertLess(straight_bounds(80, 6)[1], .13)
        self.assertGreater(straight_bounds(120, 6)[1], .13)
        self.assertAlmostEqual(straight_bounds(250, 6, .01)[0],
                               2*math.sqrt(.01/(6*math.tau*.038/60/.02)))
        for rpm, step in [(120, True), (120., 6), (150, 6), (80, 0)]:
            with self.assertRaises(ValueError):
                SprintBench(rpm, step)
        with self.assertRaises(ValueError):
            encode_motion(1, 0, 501, 0, 0)
        with self.assertRaises(ValueError):
            CruiseBench(120)

    def test_encoder_alignment_preserves_feedback_rejection(self):
        a = WheelReport(2, 0xfffffff0, (0, 10, 20, 30), (35, 25, 15, 5), 0)
        b = WheelReport(3, 24, (40, 50, 60, 70), (35, 25, 15, 5), 40)
        self.assertEqual(align_counts(a, b), (40,)*4)
        with self.assertRaisesRegex(OSError, 'unbracketed'):
            align_counts(a, WheelReport(3, 24, b.counts, (60, 25, 15, 5), 40))
        port, nav = route(120)
        nav.cruising, nav.segment_kind = True, 'turn'
        guard = port.link()._guard_type(0, None)
        self.assertIsNone(guard._increment(a, b, 200))
        self.assertIsNone(guard._increment(a, WheelReport(4, 24, b.counts, b.ages_ms, 40), 40))
        self.assertIsNotNone(guard._increment(a, b, 40))

    def test_delayed_stop_and_clearance_negative_control(self):
        for rpm in (80, 120):
            with self.subTest(rpm=rpm):
                port, nav = route(rpm)
                port.traction = 1.
                port.planner.edge_allowed = lambda a, b: a[1] > .10
                stop = port._stop_wheels
                positions = []

                def delayed_stop():
                    if any(port.rpm):
                        positions.append(port.pose)
                        port.sleep(.160)
                    stop()

                port._stop_wheels = delayed_stop
                with self.assertRaisesRegex(MissionNavigationError, 'outside_clearance'):
                    nav._approach((0., -.65, math.pi))
                port.sleep(1.)
                self.assertEqual(len(positions), 1)
                self.assertEqual(port.stops[-1]['rpm'], rpm)
                travel = math.dist(positions[0][:2], port.pose[:2])
                self.assertLessEqual(travel+.010, port.required_clear_m+1e-9)
                if rpm == 80:
                    self.assertLess(travel+.010, .130)
                else:
                    self.assertGreater(travel, .130)
                self.assertEqual(decode(port.writes[-1][1])['type'], 2)
                self.assertFalse(any(port.rpm) or port.inventory.arm.commands)

    def test_fault_at_speed(self):
        for fault, reason in [('lost', 'stale'), ('jam', 'no_wheel_progress')]:
            with self.subTest(fault=fault):
                port, nav = route(120)
                integrate = port._integrate

                def inject(turns, dt):
                    integrate(turns, dt)
                    if port.cap_ms >= 100:
                        port.fault = fault

                port._integrate = inject
                with self.assertRaisesRegex(MissionNavigationError, reason):
                    nav._approach((0., -.65, math.pi))
                port.sleep(1.)
                self.assertEqual(port.peak, 120)
                self.assertEqual(decode(port.writes[-1][1])['type'], 2)
                self.assertFalse(any(port.rpm) or port.arrivals or port.inventory.arm.commands)

    def test_turn_and_ring_delayed_revocation(self):
        for kind in ('turn', 'ring'):
            with self.subTest(kind=kind):
                port, nav = route(80)
                port.traction = 1.
                nav.transit = kind == 'turn'
                target = (0., .35, math.pi)
                if nav.transit:
                    port.pose = nav.tracker.pose = nav.stations['raw']
                    port.trace = [port.pose]
                    target = nav.RAW_TURN
                allowed = port.planner.edge_allowed
                port.planner.edge_allowed = lambda a, b: port.peak < 75 and allowed(a, b)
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
                port.sleep(1.)
                self.assertEqual(port.segments[-1]['kind'], kind)
                self.assertEqual(len(start), 1)
                trace = port.trace[start[0]:]
                radius = math.hypot(port.motion_params['length_m'], port.motion_params['width_m'])/2
                travel = sum(math.dist(a[:2], b[:2])+radius*abs(a[2]-b[2])
                             for a, b in zip(trace, trace[1:]))
                self.assertGreater(travel, .04)
                self.assertLess(travel+.010, .130)
                self.assertFalse(any(port.rpm) or port.inventory.arm.commands)
                self.assertTrue(port.check_sweep())

    def test_slip_comparison_preserves_scan_and_handling(self):
        with tempfile.TemporaryDirectory() as tmp, redirect_stdout(io.StringIO()):
            base, trial = Path(tmp)/'base', Path(tmp)/'trial'
            for directory, bench in [(base, CruiseBench(45, guarded=True, soft_stop=True,
                                                        extended=True, shared=True)),
                                     (trial, SprintBench())]:
                directory.mkdir()
                self.assertTrue(mission(directory, SECOND, 15.6, (8, 8), traction=.99, bench=bench))
            (before, after), = pairs([base], trial, 120, 6, 1)
            self.assertLess(after['ms'], before['ms'])
            self.assertLess(max(after['experiment']['scan_errors_mm']), 20)
            with self.assertRaisesRegex(ValueError, 'incomplete comparison'):
                pairs([base], trial, 120, 6, 2)
            with self.assertRaisesRegex(ValueError, 'mismatched profile'):
                pairs([base], trial, 80, 6, 1)
