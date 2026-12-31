import io
import json
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import MagicMock, Mock, call, patch

from raspberry_pi.__main__ import main
from raspberry_pi import self_test
from raspberry_pi.bridge_wire import decode, decode_motion, decode_stream
from raspberry_pi.drive import DriveLink
from raspberry_pi.mission import perform_batch, perform_task, perform_task_with_ledger
from raspberry_pi.mission_runtime import (MissionNavigationError, PiMissionRobot,
                                          PlannedStationNavigator, run_logged_task)
from raspberry_pi.task_ledger_batch import audit_file
from raspberry_pi.task_plan import competition_task


def confirmed_mechanism():
    driver = Mock()
    for action in (driver.load_raw, driver.place_roughing, driver.recover_roughing,
                   driver.place_staging, driver.confirm_batch):
        action.return_value = True
    return driver


class Clock:
    def __init__(self):
        self.time = 0.
        self.stall = False

    def sleep(self, seconds):
        self.time += 0.25 if self.stall else seconds


class SelfTestTests(unittest.TestCase):
    def test_seven_segments_and_three_faults_need_no_optional_dependencies(self):
        with patch.dict(sys.modules, serial=None, cv2=None, numpy=None), \
             patch('sys.stdout', new_callable=io.StringIO) as out:
            self.assertEqual(main(['self-test']), 0)
        result = json.loads(out.getvalue())
        self.assertTrue(result['ok'])
        self.assertEqual(result['scope'], 'Pi_memory_only')
        self.assertEqual(result['segment_ms'], 1000)
        self.assertEqual(result['motion_frames'], [20]*7)
        self.assertEqual(result['motion_frames_before_abort'], {'no_rx': 0, 'rx_lost': 2, 'crc': 1})

    def test_wrong_motion_or_late_stop_must_not_pass_self_test(self):
        original = self_test._MemoryPort.write
        for mode in ('wrong direction', 'late stop'):
            def alter(port, data):
                size = original(port, data)
                ms, frame = port.writes[-1]
                if mode == 'late stop' and ms == 1280:
                    port.writes[-1] = ms + 1, frame
                if mode == 'wrong direction' and ms == 330:
                    from raspberry_pi.bridge_wire import encode_motion
                    port.writes[-1] = ms, encode_motion(3, 330, -32, 0, 0)
                return size

            with self.subTest(mode=mode), patch.object(self_test._MemoryPort, 'write', alter), \
                 patch('sys.stderr', new_callable=io.StringIO) as err:
                self.assertEqual(main(['self-test']), 2)
                self.assertIn('self-test command mismatch', err.getvalue())


class DriveTests(unittest.TestCase):
    def test_uart_cli_without_rx_returns_error_and_never_writes_motion(self):
        clock = Clock()
        serial = MagicMock()
        stream = serial.Serial.return_value
        stream.timeout = 0
        stream.in_waiting = 0
        stream.write.side_effect = len
        with patch.dict(sys.modules, serial=serial), patch('sys.stderr', new_callable=io.StringIO) as err, \
             patch('raspberry_pi.drive.DriveLink', side_effect=lambda s, **kw: DriveLink(
                 s, clock=lambda: clock.time, sleep=clock.sleep, **kw)):
            rc = main(['drive', '--uart', 'mock', '--vx-mm-s', '32', '--vy-mm-s', '0',
                       '--wz-mrad-s', '0', '--duration-ms', '300'])
        self.assertEqual(rc, 2)
        self.assertIn('wheel feedback', err.getvalue())
        serial.Serial.assert_called_once_with('mock', 115200, timeout=0, write_timeout=0.02,
                                              exclusive=True)
        stream.reset_input_buffer.assert_called_once_with()
        self.assertEqual([decode(c.args[0])['type'] for c in stream.write.call_args_list], [2, 2])
        stream.__exit__.assert_called_once()

    def test_capture_excludes_motion_at_exact_deadline(self):
        for duration in (1, 49, 50, 51, 100, 300, 1000):
            with self.subTest(duration=duration):
                clock = Clock()
                stream = io.BytesIO()
                with DriveLink(stream, capture=True, clock=lambda: clock.time, sleep=clock.sleep) as link:
                    count = link.drive_for((32, 0, 0), duration)
                frames, tail, rejects = decode_stream(stream.getvalue())
                self.assertEqual((tail, rejects), (b'', 0))
                expected = list(range(200, 200 + duration, 50))
                self.assertEqual(count, len(expected))
                self.assertEqual([f['time_ms'] for f in frames if f['type'] == 1], expected)
                self.assertEqual((frames[-1]['type'], frames[-1]['time_ms']), (2, 200 + duration))

    def test_timed_capture_is_compatible_with_f405(self):
        clock = Clock()
        stream = io.BytesIO()
        with DriveLink(stream, capture=True, clock=lambda: clock.time, sleep=clock.sleep) as link:
            self.assertEqual(link.drive_for((30, -20, 150), 120), 3)
        frames, tail, rejects = decode_stream(stream.getvalue())
        self.assertEqual((tail, rejects), (b"", 0))
        self.assertEqual([f["type"] for f in frames], [2, 1, 1, 1, 2])
        self.assertEqual([f["seq"] for f in frames], list(range(5)))
        self.assertEqual(frames[0]["time_ms"], 200)
        self.assertEqual(frames[-1]["time_ms"], 320)
        self.assertEqual(decode_motion(frames[1]), (30, -20, 150))

    def test_scheduler_stall_stops_without_resuming_motion(self):
        clock = Clock()
        stream = io.BytesIO()
        with self.assertRaises(TimeoutError):
            with DriveLink(stream, capture=True, clock=lambda: clock.time, sleep=clock.sleep) as link:
                clock.stall = True
                link.drive_for((30, 0, 0), 300)
        frames, _, _ = decode_stream(stream.getvalue())
        self.assertEqual([f["type"] for f in frames], [2, 1, 2])


class BatchTests(unittest.TestCase):
    def test_second_batch_follows_qr_rings_and_confirms_all_before_recovery(self):
        task = competition_task("123+312+321+231")
        robot = Mock()
        perform_batch(robot, task["batches"][1], task["roughing_slots"][1], task["staging_slots"][1])
        self.assertEqual(robot.method_calls, [
            call.go_to_raw(), call.load_raw(0, 3), call.load_raw(1, 2), call.load_raw(2, 1),
            call.batch_confirm("batch_loaded", [3, 2, 1]), call.go_to_roughing(),
            call.place_roughing(0, 3, 2), call.place_roughing(1, 2, 3), call.place_roughing(2, 1, 1),
            call.event("roughing_batch_placed", codes=[3, 2, 1]),
            call.recover_roughing(0, 3, 2), call.recover_roughing(1, 2, 3), call.recover_roughing(2, 1, 1),
            call.batch_confirm("batch_recovered", [3, 2, 1]), call.go_to_staging(),
            call.place_staging(0, 3, 2), call.place_staging(1, 2, 1), call.place_staging(2, 1, 3),
        ])

    def test_rejected_load_aborts_before_leaving_raw_station(self):
        robot = Mock()
        robot.load_raw.side_effect = RuntimeError("grasp lost")
        with self.assertRaisesRegex(RuntimeError, "grasp lost"):
            perform_batch(robot, [2], [3], [2])
        self.assertEqual(robot.method_calls, [call.go_to_raw(), call.load_raw(0, 2)])

    def test_perform_task_runs_both_batches_and_calls_refill_between_them(self):
        task = competition_task("123+312+321+231")
        robot = Mock()
        refill = Mock()
        result = perform_task(robot, task, prepare_next_batch=refill)
        self.assertIs(result, task)
        refill.assert_called_once_with(task, 1)
        self.assertEqual(robot.method_calls.count(call.go_to_raw()), 2)
        self.assertEqual(robot.method_calls.count(call.batch_confirm("batch_loaded", [1, 2, 3])), 1)
        self.assertEqual(robot.method_calls.count(call.batch_confirm("batch_loaded", [3, 2, 1])), 1)
        self.assertLess(robot.method_calls.index(call.go_to_staging()),
                        robot.method_calls.index(call.go_to_raw(), 1))

    def test_perform_task_rejects_invalid_code_before_robot_activity(self):
        robot = Mock()
        with self.assertRaises(ValueError):
            perform_task(robot, "123+123+324+231")
        self.assertEqual(robot.method_calls, [])

    def test_perform_task_can_run_one_item_practice_batch(self):
        task = competition_task("123+312+321+231")
        robot = Mock()
        starts = []
        perform_task(robot, task, batch_count=1, item_limit=1,
                     on_batch_start=lambda *_args: starts.append(_args[1:]))
        self.assertEqual(starts, [(0, [1], [3], [3])])
        self.assertEqual(robot.method_calls, [
            call.go_to_raw(), call.load_raw(0, 1),
            call.batch_confirm("batch_loaded", [1]), call.go_to_roughing(),
            call.place_roughing(0, 1, 3),
            call.event("roughing_batch_placed", codes=[1]),
            call.recover_roughing(0, 1, 3),
            call.batch_confirm("batch_recovered", [1]), call.go_to_staging(),
            call.place_staging(0, 1, 3),
        ])

    def test_perform_task_refill_failure_never_starts_second_batch(self):
        task = competition_task("123+312+321+231")
        robot = Mock()
        refill = Mock(side_effect=RuntimeError("referee not ready"))
        with self.assertRaisesRegex(RuntimeError, "referee not ready"):
            perform_task(robot, task, prepare_next_batch=refill)
        self.assertEqual(robot.method_calls.count(call.go_to_raw()), 1)
        refill.assert_called_once_with(task, 1)

    def test_perform_task_with_ledger_records_only_completed_actions(self):
        task = competition_task("123+312+321+231")
        robot = Mock()
        result = perform_task_with_ledger(robot, task)
        self.assertEqual(result["ledger"], {"status": "complete", "confirmed": 24})
        self.assertEqual(len(result["rows"]), 16)
        self.assertEqual(result["events"][0]["type"], "pick_confirmed")
        self.assertEqual(result["events"][-1]["type"], "staged")

    def test_perform_task_with_ledger_does_not_confirm_failed_placement(self):
        task = competition_task("123+312+321+231")
        robot = Mock()
        robot.place_roughing.side_effect = RuntimeError("placement failed")
        rows = []
        with self.assertRaisesRegex(RuntimeError, "placement failed"):
            perform_task_with_ledger(robot, task, event_sink=rows.append)
        self.assertEqual(rows, [{"state": "batch_loaded", "batch": 1,
                                 "codes": [1, 2, 3]}])

    def test_pi_mission_robot_binds_navigation_and_mechanism_calls(self):
        navigator = Mock()
        mechanism = confirmed_mechanism()
        events = []
        robot = PiMissionRobot(navigator, mechanism, events.append)
        result = perform_task_with_ledger(robot, "123+312+321+231")
        self.assertEqual(result["ledger"], {"status": "complete", "confirmed": 24})
        self.assertEqual([call.args[0] for call in navigator.go_to.call_args_list],
                         ["raw", "roughing", "staging"] * 2)
        self.assertEqual(mechanism.load_raw.call_count, 6)
        self.assertEqual(mechanism.place_roughing.call_count, 6)
        self.assertEqual(mechanism.recover_roughing.call_count, 6)
        self.assertEqual(mechanism.place_staging.call_count, 6)
        self.assertTrue(any(row["state"] == "staging_confirmed" for row in events))

    def test_pi_mission_robot_does_not_log_failed_mechanism_action(self):
        navigator = Mock()
        mechanism = confirmed_mechanism()
        mechanism.place_staging.side_effect = RuntimeError("tray feedback lost")
        events = []
        robot = PiMissionRobot(navigator, mechanism, events.append)
        with self.assertRaisesRegex(RuntimeError, "tray feedback lost"):
            perform_task_with_ledger(robot, "123+312+321+231")
        self.assertFalse(any(row["state"] == "staging_confirmed" for row in events))

    def test_logged_task_is_audit_ready_jsonl(self):
        navigator = Mock()
        navigator.dock.return_value = None
        mechanism = confirmed_mechanism()
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "handling.jsonl"
            result = run_logged_task(navigator, mechanism, "123+312+321+231", path)
            self.assertEqual(result["ledger"], {"status": "complete", "confirmed": 24})
            audit = audit_file(path)
        self.assertEqual(audit["status"], "complete")
        self.assertEqual(audit["confirmation_events"], 24)

    def test_logged_task_writes_failure_without_claiming_complete(self):
        navigator = Mock()
        navigator.dock.return_value = None
        mechanism = confirmed_mechanism()
        mechanism.place_staging.side_effect = RuntimeError("tray feedback lost")
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "handling.jsonl"
            with self.assertRaisesRegex(RuntimeError, "tray feedback lost"):
                run_logged_task(navigator, mechanism, "123+312+321+231", path)
            audit = audit_file(path)
        self.assertEqual(audit["status"], "unknown")
        self.assertEqual(audit["reason"], "explicit_unknown")

    def test_planned_station_navigator_executes_planner_segments(self):
        planner = Mock()
        planner.plan.return_value = {
            "status": "ok",
            "path": [(0., 0., 0.), (.10, 0., 0.), (.10, .20, 1.)],
        }
        planner.transition_time.side_effect = [1.25, 2.5]
        drive_segment = Mock()
        navigator = PlannedStationNavigator(
            planner, lambda: (0., 0., 0.), drive_segment,
            {"raw": (.10, .20, 1.)}, arrival_confirm=lambda station, target: True)
        navigator.go_to("raw")
        planner.plan.assert_called_once_with((0., 0., 0.), (.10, .20, 1.))
        self.assertEqual(drive_segment.call_args_list, [
            call((.10, 0., 0.), 1.25), call((.10, .20, 1.), 2.5)])

    def test_planned_station_navigator_stops_on_no_route(self):
        planner = Mock()
        planner.plan.return_value = {"status": "no_path", "path": []}
        drive_segment = Mock()
        navigator = PlannedStationNavigator(
            planner, lambda: (0., 0., 0.), drive_segment,
            {"raw": (.10, .20, 1.)}, arrival_confirm=lambda station, target: True)
        with self.assertRaisesRegex(MissionNavigationError, "route_no_path"):
            navigator.go_to("raw")
        drive_segment.assert_not_called()


if __name__ == "__main__":
    unittest.main()
