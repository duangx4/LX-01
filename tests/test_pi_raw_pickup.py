import json
from pathlib import Path
import tempfile
import unittest

from raspberry_pi.arena_navigation import ArenaNavigator
from raspberry_pi.mission_runtime import MissionMechanismError
from raspberry_pi.raw_pickup import RawPickup
from raspberry_pi.task_ledger_batch import audit_file
from tests.pi_roughing_bench import FeedbackBench, TurntableMotion


class RawPickupTests(unittest.TestCase):
    def test_reject_invalid_switch_schedule(self):
        for schedule in (None, 4, (), (4,), (True, 8), (0, 4), (4, -1), (4, 1.5)):
            with self.subTest(schedule=schedule), self.assertRaisesRegex(ValueError, 'invalid_raw_switch_after'):
                RawPickup(None, None, None, None, None, None, switch_after=schedule)

    def test_switch_cadence_resets_on_each_pick_without_authorizing_close(self):
        self.dock()
        calls = []
        frames = []

        def miss(interval):
            self.port.sleep(interval/1000)
            frames.append(self.port.ms)
            return self.port.ms, None

        def switch():
            calls.append(len(frames))
            return len(calls) % 3 != 0

        pickup = RawPickup(self.arm, miss, None, None, None, None, next_view=switch, switch_after=(4, 8))
        for tray in (0, 1):
            with self.assertRaisesRegex(RuntimeError, 'raw_view_unconfirmed'):
                pickup.load_raw(tray, 2)
        self.assertEqual(calls, [4, 12, 20, 24, 32, 40])
        self.assertFalse(self.arm.commands)

    def dock(self, offset=8., **kwargs):
        motion = TurntableMotion(time_offset_s=offset, stop_offset_rad=.02, **kwargs)
        self.port = FeedbackBench(motion=motion)
        self.port.pose = ArenaNavigator.RAW_PICK
        self.port.arrivals.append(('raw', 0, self.port.pose))
        self.port.observe_mark('raw', None)
        self.inv = self.port.inventory
        self.arm = self.inv.arm

    def test_rotation_during_aim_requires_a_new_quiet_window(self):
        self.dock(18.8)  # Motion starts at 1200 ms, between aim and recheck.
        self.inv.driver().load_raw(0, 2)
        self.assertEqual([op for op, _ in self.arm.commands],
                         ['aim', 'aim', 'close', 'lift', 'travel', 'lower', 'open'])
        self.assertGreaterEqual(self.arm.commands[1][1], 9200+640)
        self.assertEqual(self.inv.tray, [2, None, None])

    def test_restart_during_close_never_retries_or_lifts(self):
        self.dock(18.35)  # Restart at 1650 ms; closing takes 1548..1808 ms.
        with self.assertRaisesRegex(MissionMechanismError, 'grasp_unconfirmed'):
            self.inv.driver().load_raw(0, 2)
        self.assertEqual(self.arm.commands, [('aim', 720), ('close', 1548), ('hold', 3948)])
        self.assertIn(2, self.inv.raw)
        self.assertFalse(self.inv.picks or self.inv.completed_ms)

    def test_lost_frame_breaks_quiet_interval(self):
        self.dock()
        capture = self.port.disc.capture

        def interrupted(interval):
            ms, image = capture(interval)
            return ms, None if ms == 560 else image

        self.port.disc.capture = interrupted
        self.inv.driver().load_raw(0, 2)
        self.assertEqual(self.arm.commands[0], ('aim', 1360))

    def test_stale_recheck_after_aim_cannot_authorize_close(self):
        self.dock()
        capture = self.port.disc.capture

        def delayed(interval):
            frame = capture(interval)
            if self.arm.commands:
                self.port.sleep(.16)
            return frame

        self.port.disc.capture = delayed
        with self.assertRaisesRegex(MissionMechanismError, 'raw_frame_stale'):
            self.inv.driver().load_raw(0, 2)
        self.assertEqual([op for op, _ in self.arm.commands], ['aim', 'hold'])

    def test_no_dwell_never_authorizes_pickup(self):
        self.dock(0., period_s=6., dwell_s=0., direction=-1)
        with self.assertRaisesRegex(MissionMechanismError, 'stationary_target_timeout'):
            self.inv.driver().load_raw(0, 2)
        self.assertFalse(self.arm.commands)
        self.assertLessEqual(self.port.ms, 50160)

    def test_second_batch_miss_and_lost_landing_keep_different_custody(self):
        for miss in (True, False):
            with self.subTest(miss=miss), tempfile.TemporaryDirectory() as tmp:
                path = Path(tmp) / 'raw.jsonl'
                port = FeedbackBench()
                inv = port.inventory
                arm = inv.arm
                close, observe = arm.close, arm.observe_landing

                def miss_grip(source, offset):
                    close(source, offset)
                    if len(inv.completed_ms) == 12:
                        arm.reachable = False

                if miss:
                    arm.close = miss_grip
                else:
                    arm.observe_landing = lambda: None if len(inv.completed_ms) == 12 else observe()
                reason = 'grasp_unconfirmed' if miss else 'tray_landing_unconfirmed'
                with self.assertRaisesRegex(MissionMechanismError, reason):
                    port.run(path)
                last = json.loads(path.read_text().splitlines()[-1])
                self.assertEqual((last['batch'], last['station']), (2, 'raw'))
                audit = audit_file(path)
                self.assertEqual((audit['status'], audit['confirmation_events']), ('unknown', 12))
                self.assertEqual(inv.stacks, [[1], [3], [2]])
                self.assertEqual(inv.raw, {7, 8, 9} if miss else {7, 8})
                self.assertEqual(inv.tray, [None if miss else 9, None, None])
                self.assertEqual(len(inv.completed_ms), 12)
                self.assertEqual(arm.phase, 'hold')
                self.assertFalse(any(port.rpm))
