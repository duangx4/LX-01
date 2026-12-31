import math
import unittest
from unittest.mock import Mock

from raspberry_pi.bridge_wire import decode
from raspberry_pi.mission import perform_task
from raspberry_pi.mission_runtime import (
    CallbackMissionMechanism, MissionMechanismError, MissionNavigationError, PiMissionRobot,
)
from tests.pi_motion_bench import STATIONS, WheelBench


class DriverAdapterTests(unittest.TestCase):
    def test_transit_turn_rechecks_exit_before_commanding_it(self):
        port = WheelBench()
        nav = port.navigator()
        via = ((.12, 0., 0.), (.12, 0., math.pi/2))
        goal = (.12, .12, math.pi/2)
        edge = nav.planner.edge_allowed
        nav.planner.edge_allowed = lambda start, end: end != goal and edge(start, end)
        with self.assertRaisesRegex(MissionNavigationError, 'correction_outside_clearance'):
            nav._drive_segment(goal, 10., via=via)
        self.assertEqual(port.resets, 1)
        self.assertLess(math.dist(nav.tracker.pose[:2], via[-1][:2]), .0025)
        self.assertLess(abs(nav.tracker.pose[2]-math.pi/2), .005)
        self.assertFalse(port.arrivals or any(port.rpm))
        self.assertEqual(decode(port.writes[-1][1])['type'], 2)

    def test_transit_turn_cannot_mask_stale_wheels_or_final_drift(self):
        for fault, reason in [('lost', 'stale'), ('rollback', 'arrival_drift_after_stop')]:
            with self.subTest(fault=fault):
                port = WheelBench(fault)
                nav = port.navigator()
                target = (.12, .12, math.pi/2)
                with self.assertRaisesRegex(MissionNavigationError, reason):
                    nav._drive_segment(target, 10., via=((.12, 0., 0.), (.12, 0., math.pi/2)))
                self.assertFalse(port.arrivals)
                self.assertEqual(port.resets, 1)
                self.assertEqual(decode(port.writes[-1][1])['type'], 2)

    def test_same_target_with_and_without_left_wheel_disturbance(self):
        nominal, disturbed = WheelBench(), WheelBench('disturbed')
        for port in (nominal, disturbed):
            navigator = port.navigator()
            navigator.go_to('raw')
            self.assertEqual(port.resets, 1)
            self.assertEqual(port.commands[0][1], (120, 0, 0))
            self.assertEqual([decode(data)['seq'] for _, data in port.writes],
                             list(range(len(port.writes))))
            stop_ms, stop = port.writes[-1]
            self.assertEqual(decode(stop)['type'], 2)
            self.assertGreaterEqual(port.arrivals[0][1] - stop_ms, 4 * 40)
            self.assertFalse(any(port.rpm))
            for pose in (port.pose, navigator.tracker.pose):
                self.assertLessEqual(math.dist(pose[:2], STATIONS['raw'][:2]), .005)
                self.assertLessEqual(abs(pose[2]), .01)
        normal = {ms: cmd for ms, cmd, _ in nominal.commands}
        changed = {ms: cmd for ms, cmd, _ in disturbed.commands}
        self.assertEqual(normal[680], changed[680])
        self.assertLess(changed[1280][2], normal[1280][2] - 30)
        self.assertGreater(max(p[2] for _, _, p in disturbed.commands), .04)
        self.assertGreater(disturbed.ms, nominal.ms)

    def test_navigation_failure_stops_without_grasp_or_automatic_restart(self):
        for fault, reason in [('lost', 'stale'), ('jam', 'no_wheel_progress'),
                              ('rollback', 'arrival_drift_after_stop'),
                              ('rolling', 'wheels_not_settled'), ('slip', 'arrival_unconfirmed:raw')]:
            with self.subTest(fault=fault):
                port = WheelBench(fault)
                mechanism = Mock()
                robot = PiMissionRobot(port.navigator(), mechanism)
                with self.assertRaisesRegex(MissionNavigationError, reason):
                    perform_task(robot, '123+312+321+231')
                self.assertEqual(mechanism.mock_calls, [])
                self.assertEqual(port.resets, 1)
                self.assertEqual(decode(port.writes[-1][1])['type'], 2)
                self.assertEqual(len(port.arrivals), int(fault == 'slip'))
                if fault in ('lost', 'jam'):
                    self.assertLess(port.ms, 800)

    def test_correction_must_still_have_swept_clearance(self):
        port = WheelBench('disturbed')
        navigator = port.navigator()
        edge = navigator.planner.edge_allowed
        navigator.planner.edge_allowed = lambda start, end: abs(start[2]) < .03 and edge(start, end)
        with self.assertRaisesRegex(MissionNavigationError, 'correction_outside_clearance'):
            navigator.go_to('raw')
        self.assertFalse(port.arrivals)
        self.assertEqual(decode(port.writes[-1][1])['type'], 2)

    def test_direct_driver_cannot_confirm_by_returning_none(self):
        driver = Mock()
        driver.load_raw.return_value = None
        events = []
        navigator = Mock()
        navigator.dock.return_value = None
        robot = PiMissionRobot(navigator, driver, events.append)
        with self.assertRaisesRegex(MissionMechanismError, 'load_raw_unconfirmed'):
            robot.load_raw(0, 2)
        self.assertEqual(events, [])

    def test_already_at_station_still_requires_post_stop_feedback(self):
        port = WheelBench()
        port.navigator({'raw': (0., 0., 0.)}).go_to('raw')
        self.assertFalse(port.commands)
        self.assertGreaterEqual(port.arrivals[0][1] - port.writes[-1][0], 160)

    def test_callback_mechanism_only_accepts_confirmed_transfer(self):
        callback = Mock(side_effect=[True, None, False, OSError('feedback unavailable')])
        mechanism = CallbackMissionMechanism(*[callback]*5)
        mechanism.load_raw(0, 2)
        callback.assert_called_once_with(0, 2)
        for reason in ('place_roughing_unconfirmed', 'place_roughing_unconfirmed',
                       'place_roughing_failed: feedback unavailable'):
            with self.assertRaisesRegex(MissionMechanismError, reason):
                mechanism.place_roughing(0, 2, 3)


if __name__ == '__main__':
    unittest.main()
