from dataclasses import replace
import json
from pathlib import Path
import tempfile
import unittest

from raspberry_pi.mission_runtime import MissionMechanismError
from raspberry_pi.task_ledger_batch import audit_file
from tests.pi_roughing_bench import FeedbackBench


class StagingTests(unittest.TestCase):
    def dock(self):
        self.port = FeedbackBench()
        self.inv = self.port.inventory
        self.arm = self.inv.arm
        self.driver = self.inv.driver()
        _, y = self.port.layout.staging_placements[1]
        self.port.pose = (-.88, y+.002, 0.)
        self.port.arrivals.append(('staging', 0, self.port.pose))
        self.inv.completed_ms = [0]*11
        self.inv.tray[2] = 3
        self.port.observe_mark('staging', 2)

    def prepare_upper(self):
        self.dock()
        self.driver.place_staging(2, 3, 2)
        self.assertEqual(self.inv.stacks[1], [3])
        self.inv.completed_ms.extend([0]*9)
        self.inv.tray[0] = 9
        self.port.observe_mark('staging', 2)

    def test_first_layer_requires_current_mark_and_clear_site(self):
        self.dock()
        self.inv.stacks[1].append(1)
        with self.assertRaisesRegex(MissionMechanismError, 'empty_unconfirmed'):
            self.driver.place_staging(2, 3, 2)
        self.port.observe_mark('roughing', 2)
        with self.assertRaisesRegex(MissionMechanismError, 'mark_missing'):
            self.driver.place_staging(2, 3, 2)
        self.assertFalse(self.arm.commands)

    def test_absent_wrong_or_double_base_does_not_trigger_pick(self):
        self.prepare_upper()
        for pieces in ([], [1], [3, 9]):
            self.inv.stacks[1] = pieces
            with self.assertRaisesRegex(MissionMechanismError, 'base_unconfirmed'):
                self.driver.place_staging(0, 3, 2)
        self.assertEqual(self.inv.tray[0], 9)
        self.assertEqual(sum(op == 'close' for op, _ in self.arm.commands), 1)

    def test_ground_contact_required_before_open(self):
        self.prepare_upper()
        self.arm.grounded = False
        with self.assertRaisesRegex(MissionMechanismError, 'support_unconfirmed'):
            self.driver.place_staging(0, 3, 2)
        self.assertEqual((self.arm.phase, self.arm.held), ('hold', 9))
        self.assertEqual(self.inv.stacks[1], [3])
        self.assertEqual(len(self.inv.completed_ms), 21)

    def test_settle_requires_joint_support_for_at_least_120_of_150_frames(self):
        for lost in (30, 31):
            with self.subTest(lost=lost):
                self.prepare_upper()
                read = self.arm.sample_stack

                def interrupted():
                    frame = read()
                    i = len(self.arm.stack_samples)
                    return replace(frame, grounded=i > 15, supported=not 15 < i <= lost)

                self.arm.sample_stack = interrupted
                if lost == 30:
                    self.driver.place_staging(0, 3, 2)
                    self.assertEqual(len(self.inv.completed_ms), 22)
                else:
                    with self.assertRaisesRegex(MissionMechanismError, 'stack_support_unconfirmed'):
                        self.driver.place_staging(0, 3, 2)
                    self.assertEqual(len(self.inv.completed_ms), 21)
                    self.assertEqual(self.arm.phase, 'hold')
                self.assertEqual(len(self.arm.stack_samples), 150)
                self.assertEqual(self.inv.stacks[1], [3, 9])

    def test_late_loss_of_identity_contact_exclusivity_or_geometry(self):
        for change in (dict(upper_id=3), dict(lower_id=4), dict(upper_colour=1),
                       dict(other_contact=True), dict(lower_radial_mm=10.1), dict(offset_mm=10.1),
                       dict(separation_mm=58.4), dict(tilt_deg=3.1), dict(ms=0)):
            with self.subTest(change=change):
                self.prepare_upper()
                read = self.arm.sample_stack

                def shifted():
                    frame = read()
                    return replace(frame, **change) if len(self.arm.stack_samples) == 150 else frame

                self.arm.sample_stack = shifted
                reason = 'stack_feedback_gap' if 'ms' in change else 'stack_unstable'
                with self.assertRaisesRegex(MissionMechanismError, reason):
                    self.driver.place_staging(0, 3, 2)
                self.assertEqual(len(self.inv.completed_ms), 21)
                self.assertEqual(self.inv.stacks[1], [3, 9])

    def test_failed_final_stack_retains_only_the_verified_prefix(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / 'stack.jsonl'
            port = FeedbackBench()
            inv = port.inventory
            read = inv.arm.sample_stack

            def missing():
                frame = read()
                return None if len(inv.arm.stack_samples) == 450 else frame

            inv.arm.sample_stack = missing
            with self.assertRaisesRegex(MissionMechanismError, 'stack_feedback_gap'):
                port.run(path)
            last = json.loads(path.read_text().splitlines()[-1])
            self.assertEqual((last['batch'], last['station']), (2, 'staging'))
            audit = audit_file(path)
            self.assertEqual((audit['status'], audit['confirmation_events']), ('unknown', 23))
            self.assertEqual(inv.stacks, [[1, 7], [3, 9], [2, 8]])
            self.assertEqual(inv.arm.phase, 'hold')
            self.assertFalse(any(port.rpm))
