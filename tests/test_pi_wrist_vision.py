"""One native wrist stream shared by raw pickup and both stationary sites."""
from dataclasses import asdict, replace
import json
import math
import os
from pathlib import Path
import tempfile
import unittest

import cv2

from raspberry_pi.arena_navigation import ArenaNavigator
from raspberry_pi.mission_runtime import MissionMechanismError, MissionNavigationError, WheelPoseTracker
from raspberry_pi.task_ledger_batch import audit_file
from simulation.webots.mecanum.raw_turntable import TurntableMotion
from tests.pi_wrist_bench import WristBench
from tests.test_pi_logged_e2e import FIRST, SECOND


def stopped(*, covered=True, bias=0.):
    port = WristBench()
    port.pose = (0., -.88, math.pi/2)
    port.tracker = WheelPoseTracker((bias, -.88, math.pi/2))
    port.arrivals.append(('roughing', 0, port.pose))
    port.anchor = ('roughing', 1)
    if covered:
        port.inventory.rough = [1, 2, 3]
        for i, point in enumerate(port.layout.roughing_placements, 1):
            port.inventory.arm.ring_xy['ring', i] = point
    return port, port.rows['roughing']


class WristTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        if os.getenv('LX01_WRIST_RECORD') == '1':
            cls.out = Path(tempfile.mkdtemp(prefix='pi-wrist-', dir='logs'))
            print(cls.out)
        else:
            tmp = tempfile.TemporaryDirectory()
            cls.addClassCleanup(tmp.cleanup)
            cls.out = Path(tmp.name)

    def save(self, name, **data):
        (self.out / (name+'.json')).write_text(json.dumps(data, indent=2), encoding='utf-8')

    def test_native_two_batches(self):
        for code, stacks in [(FIRST, [[2, 8], [3, 9], [1, 7]]), (SECOND, [[1, 7], [3, 9], [2, 8]])]:
            with self.subTest(code=code):
                port = WristBench()
                port.code = code
                name = code[:3]
                path = self.out / (name+'.jsonl')
                port.run(path)
                inv, arm = port.inventory, port.inventory.arm
                audit, sweep = audit_file(path), port.check_sweep()
                frames = port.disc.frames
                self.save(name, code=code, audit=audit, sweep=sweep, virtual_ms=port.ms,
                          confirmed_180s=sum(t <= 180000 for t in inv.completed_ms),
                          landings=arm.landings, picks=inv.picks, stacks=inv.stacks, scans=port.scans,
                          records=port.records, views=port.views, raw=frames,
                          switch_after=port.disc.switch_after, switches=port.disc.switches,
                          stack_feedback=[asdict(s) for s in arm.stack_samples])
                self.assertEqual((audit['status'], audit['confirmation_events']), ('complete', 24))
                self.assertTrue(sweep)
                self.assertFalse(inv.raw or arm.held or any(port.rpm))
                self.assertEqual(inv.rough+inv.tray, [None]*6)
                self.assertEqual(inv.stacks, stacks)
                self.assertEqual(sorted(inv.picks), [1, 2, 3, 7, 8, 9])
                self.assertEqual((len(inv.completed_ms), len(arm.landings)), (24, 24))
                flat = [r[-1] for r in arm.landings if r[2][0] in ('ring', 'staging')]
                upper = [r[-1] for r in arm.landings if r[2][0] == 'stack']
                self.assertEqual((len(flat), len(upper), len(arm.stack_samples)), (9, 3, 450))
                self.assertLess(max(flat+upper), 1.5)
                self.assertLess(max(s.offset_mm for s in arm.stack_samples), 1.5)
                self.assertEqual((len(port.records), len(port.views), len(port.images)), (18, 36, 36))
                self.assertTrue(all(im.shape == (480, 640, 3) for im in port.images))
                self.assertTrue(all(r['requested'] == r['mark']['number'] for r in port.records))
                self.assertLess(max(r['projection_mm'] for r in port.records), .1)
                caps = [r['cap_mm'] for r in port.records if r['cap_mm'] is not None]
                self.assertEqual(len(caps), 9)
                self.assertLess(max(caps), .1)
                self.assertTrue({2.94, -2.94} <= {v['yaw'] for _, _, v in frames})
                self.assertLessEqual(len(port.disc.switches), 8)
                timeline = [(t, v['epoch']) for t, _, v in frames]
                timeline.extend((v['stamp'], v['optical']['epoch']) for v in port.views)
                epochs = [e for _, e in sorted(timeline)]
                self.assertEqual(epochs, sorted(epochs))
                self.assertEqual(len({v['optical']['epoch'] for v in port.views}), 36)
                for a, b in zip(port.views[::2], port.views[1::2]):
                    self.assertAlmostEqual(b['optical']['left']-a['optical']['left'], .016, places=6)
                for i in (0, 6, 7, 30):
                    self.assertTrue(cv2.imwrite(str(self.out / f'{name}-{i}.png'), port.images[i]))

    def test_shared_one_pitch_error_is_not_an_identity(self):
        for shift, requested in [(.15, 1), (-.15, 3)]:
            for covered in (True, False):
                with self.subTest(shift=shift, covered=covered):
                    port, row = stopped(covered=covered, bias=shift)
                    self.assertIsNone(port.observe_mark('roughing', requested))
                    self.assertEqual(row.reason, 'unexpected_neighbour' if covered else 'map_number_conflict')
                    self.assertIsNone(row.take_site(requested))

    def test_two_views_required(self):
        for fault, reason in [('missing', 'missing_frame'), ('old', 'wrong_exposure_pose'),
                              ('same', 'views_disagree'), ('late', 'views_timeout'),
                              ('moved', 'views_disagree'), ('expired', 'expired_frame'),
                              ('no-fix', 'unanchored_pose'), ('wrong-size', 'invalid_frame')]:
            with self.subTest(fault=fault):
                port, row = stopped()
                if fault == 'no-fix':
                    port.anchor = None
                if fault == 'same':
                    row.select_view = lambda index: port.select_view(0)

                def capture():
                    if len(port.views) == 1:
                        return port.capture()
                    self.assertIsNone(row.take_site(2))
                    if fault == 'missing':
                        return None
                    if fault == 'late':
                        port.sleep(.5)
                    if fault == 'moved':
                        port.pose = (.001, -.88, math.pi/2)
                    stamp, (view, image) = port.capture()
                    if fault == 'old':
                        view = replace(view, epoch=view.epoch-1)
                    if fault == 'expired':
                        port.sleep(.084)
                    if fault == 'wrong-size':
                        image = image[:, :-1]
                    return stamp, (view, image)

                row.capture = capture
                self.assertIsNone(port.observe_mark('roughing', 2))
                self.assertEqual(row.reason, reason)
                self.assertIsNone(row.take_site(2))

    def test_result_bound_to_stop_wrist_and_fix(self):
        for change in ('none', 'move', 'wrist', 'fix', 'delay'):
            with self.subTest(change=change):
                port, row = stopped()
                self.assertIsNotNone(port.observe_mark('roughing', 2))
                if change == 'move':
                    port.commands.append(None)
                elif change == 'wrist':
                    port.select_view(1)
                elif change == 'fix':
                    port.anchor = None
                elif change == 'delay':
                    port.sleep(.084)
                self.assertEqual(row.take_site(2) is not None, change == 'none')
                self.assertIsNone(row.take_site(2))

    def test_raw_exposure_cannot_outlive_aim_or_failed_switch(self):
        for fault in ('raw_exposure_pose', 'raw_view_unconfirmed'):
            with self.subTest(fault=fault):
                port = WristBench()
                port.pose = ArenaNavigator.RAW_PICK
                port.arrivals.append(('raw', 0, port.pose))
                port.observe_mark('raw', None)
                arm, disc = port.inventory.arm, port.disc
                capture = disc.capture

                def recheck(interval):
                    stamp, (view, image) = capture(interval)
                    self.assertEqual(image.shape, (480, 640, 3))
                    if arm.commands:
                        view = replace(view, epoch=view.epoch-1)
                    if fault == 'raw_view_unconfirmed':
                        image.fill(100)
                    return stamp, (view, image)

                disc.capture = recheck
                if fault == 'raw_view_unconfirmed':
                    disc.next_view = lambda: True  # Acknowledged without a new pose.
                with self.assertRaisesRegex(MissionMechanismError, fault):
                    port.inventory.driver().load_raw(0, 2)
                self.assertEqual([op for op, _ in arm.commands], ['aim', 'hold'] if fault == 'raw_exposure_pose' else [])
                self.assertFalse(port.inventory.picks)

    def test_rejected_fast_switch_stops_on_turntable_restart(self):
        port = WristBench()
        port.code = FIRST
        port.disc.switch_after = (2, 8)
        port.disc.motion = TurntableMotion(time_offset_s=7., stop_offset_rad=.02)
        path = self.out / 'restart.jsonl'
        with self.assertRaisesRegex(MissionMechanismError, 'grasp_unconfirmed'):
            port.run(path)
        inv = port.inventory
        audit = audit_file(path)
        # The first piece is seated, but batch_loaded requires all three.
        self.assertEqual((audit['status'], audit['confirmation_events']), ('unknown', 12))
        self.assertEqual(len(inv.completed_ms), 13)
        self.assertEqual([op for op, _ in inv.arm.commands[-2:]], ['close', 'hold'])
        self.assertFalse(any(port.rpm))
        self.assertIn(8, inv.raw)
        self.assertEqual(inv.tray, [9, None, None])

    def test_bad_second_exposure_preserves_confirmed_prefix(self):
        for count, fault in [(6, 'occluded'), (21, 'expired_frame')]:
            def inject(port, image):
                if len(port.inventory.completed_ms) == count and len(port.views) % 2 == 0:
                    if fault == 'occluded':
                        image.fill(100)
                    else:
                        port.sleep(.084)

            with self.subTest(fault=fault):
                port = WristBench(inject)
                path = self.out / (fault+'.jsonl')
                with self.assertRaises(MissionNavigationError):
                    port.run(path)
                inv = port.inventory
                closes = sum(op == 'close' for op, _ in inv.arm.commands)
                audit = audit_file(path)
                self.assertTrue(cv2.imwrite(str(self.out / (fault+'.png')), port.images[-1]))
                self.save(fault, audit=audit, closes=closes, records=port.records, views=port.views)
                self.assertEqual((audit['status'], audit['confirmation_events']), ('unknown', count))
                self.assertEqual((len(inv.completed_ms), closes), (count, count))
                self.assertFalse(any(port.rpm))
                self.assertTrue(port.records[-1]['reason'])
                if fault == 'expired_frame':
                    self.assertEqual(port.records[-1]['reason'], fault)
