"""Single-stop roughing, fallback before gripping, and custody after a fault."""
from dataclasses import replace
import math
import unittest
from unittest.mock import patch

from raspberry_pi.mission_runtime import MissionMechanismError, MissionNavigationError, WheelPoseTracker
from tests.pi_pair_stop import PairBench, loaded_turn_ms, plan_pass, side_clearance
from tests.test_pi_arena_transfer import TimedInventory


def before_pair(**kwargs):
    port = PairBench(**kwargs)
    port.pose = (-.15, -.88, math.pi/2)
    port.tracker = WheelPoseTracker(port.pose, heading=port.heading)
    port.arrivals.append(('roughing', 0, port.pose))
    port.anchor = ('roughing', 1)
    port.inventory.completed_ms = [0]*4
    port.inventory.tray = [None, 1, 2]
    nav = port.navigator_type(port.planner, port.tracker, port.link, parked_fix=port.localize,
                              arrival_confirm=port.observe_station, travel_ready=port.stow,
                              observe_mark=port.observe_mark, gain=3.5)
    assert nav.plan.pop(0) == (3, 3)
    return port, nav, port.inventory.driver()


class PairTests(unittest.TestCase):
    def test_direction_reach_and_clearance(self):
        points = PairBench().layout.roughing_placements
        self.assertEqual(plan_pass(points, (3, 1, 2)), [(3, 3), (1, 2), (2, 2)])
        self.assertEqual(plan_pass(points, (2, 3, 1)), [(2, 3), (3, 3), (1, 1)])
        self.assertEqual(plan_pass(points, (3, 2, 1)), [(3, 3), (2, 2), (1, 1)])
        self.assertGreater(side_clearance((-.245, -.15), -.15), .010)
        self.assertIsNone(side_clearance((-.245, .15), .15))
        self.assertIsNone(side_clearance((-.245, -.15), 0.))  # View enters swept tray disk.
        self.assertIsNone(side_clearance((math.nan, -.15), -.15))
        with patch('tests.pi_pair_stop.EXCLUSION', .14):
            self.assertEqual(plan_pass(points, (3, 1, 2)), [(3, 3), (1, 1), (2, 2)])

    def test_one_stop_fresh_views_and_no_stale_authorization(self):
        port, nav, driver = before_pair()
        nav.dock('roughing', 1)
        driver.place_roughing(1, 1, 1)
        self.assertIsNone(port.take_roughing_site(1))
        parked = port.pose, port.resets, len(port.commands)
        nav.dock('roughing', 2)
        driver.place_roughing(2, 2, 2)
        self.assertEqual((port.pose, port.resets, len(port.commands)), parked)
        self.assertEqual(port.inventory.rough, [1, 2, None])
        self.assertEqual([r['mark']['number'] for r in port.records], [1, 2])
        self.assertEqual([v['optical']['epoch'] for v in port.views], [1, 2, 3, 4])
        self.assertEqual(port.records[1]['captured_ms']-port.inventory.completed_ms[4], 480)
        self.assertLess(max(r[-1] for r in port.inventory.arm.landings), 1.5)

    def test_unreadable_side_view_reparks_before_first_close(self):
        port, nav, driver = before_pair()
        def hide_side(p, frame):
            if p.view_left:
                frame.fill(230)
        port.inject = hide_side
        nav.dock('roughing', 1)
        self.assertEqual(len(port.rejected), 1)
        self.assertEqual(port.rejected[0]['exposure_ms'], 240)
        self.assertFalse(port.inventory.arm.commands)
        self.assertAlmostEqual(port.pose[0], .15, delta=.005)
        self.assertIsNone(nav.reuse)
        driver.place_roughing(1, 1, 1)
        nav.dock('roughing', 2)
        self.assertAlmostEqual(port.pose[0], 0., delta=.005)
        self.assertEqual(sum(op == 'close' for op, _ in port.inventory.arm.commands), 1)

    def test_insufficient_observed_clearance_discarded_before_fallback(self):
        port, nav, _ = before_pair()
        with patch('tests.pi_pair_stop.side_clearance', return_value=None):
            nav.dock('roughing', 1)
        self.assertEqual(port.rejected[0]['record']['reason'], 'side_clearance')
        self.assertIsNone(nav.reuse)
        self.assertLess(abs(port.take_roughing_site(1).ground[1]), .005)
        self.assertFalse(port.inventory.arm.commands)

    def test_lost_stop_during_inspection_cannot_trigger_redocking(self):
        port, nav, _ = before_pair()
        port.inject = lambda p, frame: setattr(p, 'deployed', True)
        with self.assertRaisesRegex(MissionNavigationError, 'side_stop_lost'):
            nav.dock('roughing', 1)
        self.assertEqual(port.resets, 1)
        self.assertFalse(port.inventory.arm.commands or port.rejected)

    def test_missing_localization_prevents_fallback(self):
        port, nav, _ = before_pair()
        port.anchor = None
        with self.assertRaisesRegex(MissionNavigationError, 'side_fallback_unconfirmed'):
            nav.dock('roughing', 1)
        self.assertEqual(port.resets, 1)
        self.assertFalse(port.inventory.arm.commands or port.rejected)

    def test_missing_second_site_cannot_use_first_frames(self):
        port, nav, driver = before_pair()
        nav.dock('roughing', 1)
        driver.place_roughing(1, 1, 1)
        port.inject = lambda p, frame: frame.fill(230)
        with self.assertRaisesRegex(MissionNavigationError, 'work_mark_missing'):
            nav.dock('roughing', 2)
        self.assertIsNone(port.take_roughing_site(2))
        self.assertEqual(port.inventory.tray, [None, None, 2])
        self.assertEqual(len(port.inventory.completed_ms), 5)

    def test_loss_during_transfer_holds_without_retry(self):
        port, nav, driver = before_pair()
        nav.dock('roughing', 1)
        arm = port.inventory.arm
        read = arm.sample
        arm.sample = lambda: replace(read(), jaws=1) if arm.phase == 'travel' else read()
        with self.assertRaisesRegex(MissionMechanismError, 'travel_grip_lost'):
            driver.place_roughing(1, 1, 1)
        self.assertEqual([name for name, _ in arm.commands], ['close', 'lift', 'travel', 'hold'])
        self.assertEqual((arm.held, len(port.inventory.completed_ms)), (1, 4))
        self.assertFalse(port.rejected)

    def test_turn_cost_is_local_and_advances_the_clock(self):
        extra = loaded_turn_ms(-.150)-loaded_turn_ms(0.)
        self.assertEqual(extra, 1360)
        for charge in (True, False):
            port, nav, driver = before_pair(charge_turn=charge)
            nav.dock('roughing', 1)
            start = port.ms
            driver.place_roughing(1, 1, 1)
            self.assertEqual(port.ms-start, 3160+charge*extra)
            self.assertEqual(TimedInventory.durations[1][1], 3160)
