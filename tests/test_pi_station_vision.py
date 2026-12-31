from dataclasses import asdict, replace
import json
import math
import os
from pathlib import Path
import tempfile
from time import perf_counter
import unittest

import cv2
import numpy as np

from raspberry_pi.mission_runtime import MissionMechanismError, MissionNavigationError
from raspberry_pi.station_vision import ParkedMarks, locate_empty_mark
from raspberry_pi.task_ledger_batch import audit_file
from tests.pi_mark_bench import (CALIBRATION, ImageBench, RowBench, draw_piece,
                                 recovery_image, render, row_image)
from tests.pi_roughing_bench import FeedbackBench
from tests.test_pi_logged_e2e import FIRST, SECOND


class MarkTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        if os.getenv('LX01_MARK_RECORD') == '1':
            cls.out = Path(tempfile.mkdtemp(prefix='pi-marks-', dir='logs'))
            print(cls.out)
        else:
            tmp = tempfile.TemporaryDirectory()
            cls.addClassCleanup(tmp.cleanup)
            cls.out = Path(tmp.name)

    def save(self, name, data):
        (self.out / (name+'.json')).write_text(json.dumps(data, indent=2), encoding='utf-8')

    def test_rectified_views_and_rejections(self):
        seed = 721094
        rng = np.random.default_rng(seed)
        summary = {}
        negative = ('wrong', 'ambiguous', 'covered', 'fake', 'scale')
        for scene in ('normal', 'noise', 'shadow', 'occlusion', 'perspective', 'calibration', 'combined', *negative):
            rows = []
            camera = CALIBRATION
            if scene in ('calibration', 'combined'):
                camera = replace(camera, mm_per_px=.32064, principal_px=(200.4, 199.7))
            elif scene == 'scale':
                camera = replace(camera, mm_per_px=.35)
            for i in range(24):
                number = i%3 + 1
                requested = number%3 + 1 if scene == 'wrong' else number
                centre = tuple(rng.uniform(179., 221., 2))
                light = float(rng.uniform(.58, 1.07))
                noise_seed = int(rng.integers(2**31))
                gray = render(number, centre, scene=scene, light=light, seed=noise_seed)
                observer = ParkedMarks(camera, capture=lambda: (100, gray), now_ms=lambda: 100,
                                       heading=lambda: 0., parked=lambda: ('roughing', 1))
                start = perf_counter()
                result = observer.observe_mark('roughing', requested)
                row = dict(ms=(perf_counter()-start)*1000, number=number, requested=requested,
                           centre=centre, light=light, seed=noise_seed, reason=observer.reason,
                           captured_ms=observer.captured_ms, mark=asdict(observer.mark) if observer.mark else None)
                if result is None:
                    if i == 0 or scene not in negative:
                        self.assertTrue(cv2.imwrite(str(self.out / f'{scene}-{i}.png'), gray))
                else:
                    truth = (-.245+(200-centre[1])*.00032, (200-centre[0])*.00032)
                    row.update(px=math.dist(observer.mark.centre_px, centre),
                               mm=math.dist(result[:2], truth)*1000,
                               single_px=math.dist(observer.mark.single_px, centre),
                               single_mm=math.dist(camera.project(observer.mark.single_px), truth)*1000)
                rows.append(row)
            self.save(scene, dict(seed=seed, calibration=asdict(camera), rows=rows))
            valid = [r for r in rows if r['reason'] is None]
            correct = [r for r in valid if scene not in negative and r['mark']['number'] == r['number']]
            stats = dict(n=len(rows), correct=len(correct), false=len(valid)-len(correct),
                         rejected=len(rows)-len(valid), median_ms=float(np.median([r['ms'] for r in rows])))
            if correct:
                for key in ('px', 'mm', 'single_px', 'single_mm'):
                    stats[key] = np.percentile([r[key] for r in correct], [95, 100]).tolist()
            summary[scene] = stats
            with self.subTest(scene=scene):
                self.assertEqual(stats['false'], 0)
                if scene not in negative:
                    self.assertEqual(stats['correct'], len(rows))
                    self.assertLess(stats['mm'][1], .35)
        self.save('summary', summary)

    def test_no_unidentified_or_multiple_target(self):
        gray = render(1, (200., 200.))
        for image in (None, gray.astype(float), np.zeros_like(gray), np.hstack([gray, gray]),
                      render(4, (200., 200.)), render(0, (200., 200.))):
            with self.assertRaises(ValueError):
                locate_empty_mark(image, .32)

    def test_new_exposure_and_single_use_at_same_stop(self):
        gray = render(2, (206., 192.))
        now, visit = 500, ('roughing', 1)
        observer = ParkedMarks(CALIBRATION, capture=lambda: (stamp, gray), now_ms=lambda: now,
                               parked=lambda: visit, heading=lambda: 1.23)
        for stamp in (499, 501, float('nan'), None):
            self.assertIsNone(observer.observe_mark('roughing', 2))
            self.assertEqual(observer.reason, 'invalid_frame_time')
        stamp = now
        f, left, yaw = observer.observe_mark('roughing', 2)
        self.assertAlmostEqual(f, -.245+.00256, places=5)
        self.assertAlmostEqual(left, -.00192, places=5)
        self.assertEqual(yaw, 1.23)
        self.assertEqual(observer.take_offset('roughing', 2), (f, left))
        self.assertIsNone(observer.take_offset('roughing', 2))
        self.assertIsNone(observer.observe_mark('roughing', 2))
        self.assertEqual(observer.reason, 'replayed_frame')
        for changed in (None, ('staging', 1), ('roughing', 2), ('roughing', 1)):
            visit = ('roughing', 1)
            now += 1
            stamp = now
            self.assertIsNotNone(observer.observe_mark('roughing', 2))
            if changed == visit:
                now += 81
            visit = changed
            self.assertIsNone(observer.take_offset('roughing', 2))
        self.assertIsNone(observer.observe_mark('staging', 2))
        self.assertEqual(observer.reason, 'not_parked')

    def run_prefix(self, name, code=SECOND, fault=None):
        path = self.out / (name+'.jsonl')
        port = ImageBench(fault)
        port.code = code
        with self.assertRaisesRegex(MissionNavigationError, 'work_mark_missing:roughing:3'):
            port.run(path)
        arm = port.inventory.arm
        audit = audit_file(path)
        closes = sum(op == 'close' for op, _ in arm.commands)
        self.save(name, dict(code=code, fault=fault, records=port.records, landings=arm.landings,
                             audit=audit, closes=closes, virtual_ms=port.ms))
        for i, image in enumerate(port.images):
            self.assertTrue(cv2.imwrite(str(self.out / f'{name}-{i}.png'), image))
        self.assertEqual(audit['status'], 'unknown')
        self.assertEqual(audit['confirmation_events'], len(port.inventory.completed_ms))
        self.assertEqual(closes, port.records[-1]['closes'])
        self.assertFalse(any(port.rpm))
        self.assertIsNone(port.ring_offset(3))
        return port

    def test_stopped_placements_then_covered_number_blocks_recovery(self):
        for code, contents in [(SECOND, [1, 3, 2]), (FIRST, [2, 3, 1])]:
            with self.subTest(code=code):
                port = self.run_prefix(code[:3], code)
                self.assertTrue(port.check_sweep())
                self.assertEqual(port.inventory.rough, contents)
                self.assertEqual(port.inventory.tray, [None]*3)
                self.assertEqual(len(port.inventory.completed_ms), 6)
                self.assertEqual([r['mark']['number'] for r in port.records[:3]], [3, 1, 2])
                self.assertLess(max(r['projection_mm'] for r in port.records[:3]), .1)
                self.assertLess(max(r[-1] for r in port.inventory.arm.landings[3:]), 1.5)
                self.assertEqual(port.records[-1]['reason'], 'neighbour_ambiguous')

    def test_bad_first_frame_never_starts_transfer(self):
        for fault, reason in [('wrong', 'wrong_number'), ('missing', 'missing_frame'),
                              ('expired', 'expired_frame'), ('scale', 'ring_coverage_or_scale')]:
            with self.subTest(fault=fault):
                port = self.run_prefix('fault-'+fault, fault=fault)
                self.assertEqual(port.records[-1]['reason'], reason)
                self.assertEqual(len(port.inventory.completed_ms), 3)
                self.assertEqual(port.inventory.rough, [None]*3)
                self.assertEqual(port.inventory.tray, [2, 1, 3])
                self.assertEqual(port.records[-1]['closes'], 3)

    def test_full_row_paired_missions(self):
        for figure in (False, True):
            for code, stacks in [(SECOND, [[1, 7], [3, 9], [2, 8]]), (FIRST, [[2, 8], [3, 9], [1, 7]])]:
                baseline = FeedbackBench()
                if figure:
                    baseline.layout.roughing_placements = baseline.layout.roughing_placements[::-1]
                for source, port in [('feedback', baseline), ('row', RowBench(figure_one=figure))]:
                    name = f'{source}-{code[:3]}-{"figure1" if figure else "legacy"}'
                    with self.subTest(case=name):
                        path = self.out / (name+'.jsonl')
                        port.code = code
                        port.run(path)
                        inv = port.inventory
                        arm = inv.arm
                        audit = audit_file(path)
                        sweep = port.check_sweep()
                        flat = [r[-1] for r in arm.landings if r[2][0] in ('ring', 'staging')]
                        upper = [r[-1] for r in arm.landings if r[2][0] == 'stack']
                        records = getattr(port, 'records', [])
                        self.save(name, dict(code=code, audit=audit, sweep=sweep, records=records,
                                             virtual_ms=port.ms, confirmed_180s=sum(t <= 180000 for t in inv.completed_ms),
                                             landings=arm.landings, stacks=inv.stacks, picks=inv.picks,
                                             stack_feedback=[asdict(s) for s in arm.stack_samples],
                                             traction=.996, stop_offset_rad=.02))
                        self.assertEqual((audit['status'], audit['confirmation_events']), ('complete', 24))
                        self.assertEqual((len(inv.completed_ms), len(arm.landings)), (24, 24))
                        self.assertTrue(sweep)
                        self.assertFalse(inv.raw or arm.held or any(port.rpm))
                        self.assertEqual(inv.rough + inv.tray, [None]*6)
                        self.assertEqual(inv.stacks, stacks)
                        self.assertEqual((len(flat), len(upper), len(arm.stack_samples)), (9, 3, 450))
                        self.assertLess(max(flat), 1.5)
                        self.assertLess(max(upper), 1.5)
                        self.assertLess(max(s.offset_mm for s in arm.stack_samples), 1.5)
                        if source == 'row':
                            self.assertEqual(len(records), 18)
                            self.assertEqual(port.commands, baseline.commands)
                            self.assertEqual(inv.completed_ms, baseline.inventory.completed_ms)
                            self.assertTrue(all(r['requested'] == r['mark']['number'] for r in records))
                            self.assertLess(max(r['projection_mm'] for r in records), .1)
                            caps = [r['cap_mm'] for r in records if r['cap_mm'] is not None]
                            self.assertEqual(len(caps), 9)
                            self.assertLess(max(caps), .1)
                            for i in (3, 15):
                                self.assertTrue(cv2.imwrite(str(self.out / f'{name}-{i}.png'), port.images[i]))

    def test_row_failures_never_start_a_transfer(self):
        for fault, count, reason in [('missing-end', 6, 'row_ambiguous'), ('occupied', 9, 'empty_unconfirmed'),
                                     ('wrong-base', 21, 'base_unconfirmed'), ('double', 21, 'single_collar_unconfirmed'),
                                     ('expired-base', 21, 'expired_frame')]:
            def inject(port, image):
                if len(port.inventory.completed_ms) != count:
                    return
                if fault == 'missing-end':
                    image[:, :415] = 230
                elif fault == 'expired-base':
                    port.sleep(.084)
                elif fault == 'wrong-base':
                    target = image[:, 952:1353]
                    target[:] = target[:, :, ::-1].copy()  # Blue base appears red.
                else:
                    draw_piece(image, (-.245, .001), (0, 0, 240), int(fault == 'double'))

            with self.subTest(fault=fault):
                port = RowBench(inject)
                path = self.out / (fault+'.jsonl')
                with self.assertRaises((MissionMechanismError, MissionNavigationError)) as failure:
                    port.run(path)
                inv = port.inventory
                closes = sum(op == 'close' for op, _ in inv.arm.commands)
                audit = audit_file(path)
                self.assertTrue(cv2.imwrite(str(self.out / (fault+'.png')), port.images[-1]))
                self.save(fault, dict(records=port.records, audit=audit, failure=str(failure.exception),
                                      closes=closes, stacks=inv.stacks, rough=inv.rough, tray=inv.tray))
                self.assertIn(reason, port.records[-1]['reason'] or str(failure.exception))
                self.assertEqual((audit['status'], audit['confirmation_events']), ('unknown', count))
                self.assertEqual(len(inv.completed_ms), count)
                self.assertEqual(closes, port.records[-1]['closes'])
                self.assertFalse(any(port.rpm))

    def test_staging_shift_and_absent_or_double_base(self):
        port = RowBench()
        inv, row = port.inventory, port.rows['staging']
        driver = inv.driver()
        port.pose = (-.88, .002, 0.)
        port.arrivals.append(('staging', 0, port.pose))
        inv.completed_ms = [0]*11
        inv.tray[2] = 3
        self.assertIsNotNone(port.observe_mark('staging', 2))
        driver.place_staging(2, 3, 2)
        inv.completed_ms.extend([0]*9)
        inv.tray[0] = 9
        inv.stacks[1].clear()
        self.assertIsNotNone(port.observe_mark('staging', 2))
        with self.assertRaisesRegex(MissionMechanismError, 'base_unconfirmed'):
            driver.place_staging(0, 3, 2)
        inv.stacks[1] = [3, 9]
        inv.arm.ring_xy['stack', 2] = (-1.125, .001)
        port.sleep(.004)
        self.assertIsNone(port.observe_mark('staging', 2))
        self.assertEqual(row.reason, 'single_collar_unconfirmed')
        self.assertIsNone(row.take_site(2))
        self.assertEqual(sum(op == 'close' for op, _ in inv.arm.commands), 1)
        inv.stacks[1] = [3]
        del inv.arm.ring_xy['stack', 2]
        inv.arm.ring_xy['staging', 2] = (-1.125, .001)
        port.sleep(.004)
        self.assertIsNotNone(port.observe_mark('staging', 2))
        self.assertLess(port.records[-1]['cap_mm'], .1)
        driver.place_staging(0, 3, 2)
        self.assertLess(inv.arm.stack_samples[-1].offset_mm, .4)
        self.assertEqual(len(inv.arm.stack_samples), 150)

    def test_row_identity_and_one_use(self):
        port = RowBench()
        port.arrivals.append(('roughing', 0, port.pose))
        row = port.rows['roughing']
        for ring, point in enumerate(port.layout.roughing_placements, 1):
            port.pose = (point[0]+.0048, -.88, math.pi/2+.004)
            port.sleep(.004)
            self.assertIsNotNone(row.observe_mark('roughing', ring), row.reason)
            self.assertIsNotNone(row.take_site(ring))
            self.assertIsNone(row.take_site(ring))
            port.sleep(.004)
            self.assertIsNone(row.observe_mark('roughing', ring%3+1))
            self.assertEqual(row.reason, 'wrong_number')
            self.assertIsNone(row.take_site(ring))
        image = row_image(port, 'roughing')
        port.pose = (point[0], -.88, math.pi/2)
        wrong = row_image(port, 'roughing')
        wrong[:, 952:1353] = render(1, (200., 200.))[:, :, None]
        for frame, reason in [(image[:, ::-1], 'digit_ambiguous'), (wrong, 'row_number_conflict'),
                              (image[:0], 'invalid_frame'),
                              (image[:, 500:-500], 'narrow_view')]:
            row.capture = lambda: (port.ms, frame)
            port.sleep(.004)
            self.assertIsNone(row.observe_mark('roughing', 3))
            self.assertEqual(row.reason, reason)

    def single_piece(self, **scene):
        port = ImageBench()
        inv = port.inventory
        x, _ = port.layout.roughing_placements[2]
        port.pose = (x+.003, -.881, math.pi/2)
        port.arrivals.append(('roughing', 0, port.pose))
        inv.tray[0] = 2
        inv.completed_ms = [0]*3
        self.assertIsNotNone(port.observe_mark('roughing', 3))
        inv.driver().place_roughing(0, 2, 3)
        x, y = inv.arm.ring_xy['ring', 3]
        inv.arm.ring_xy['ring', 3] = x, y+.0004
        image = recovery_image(port, **scene)
        port.marks = port.recovery
        port.recovery.capture = lambda: (port.ms, image)
        return port, image

    def test_shifted_piece_needs_cap_projection_not_ring(self):
        for reacquire in (False, True):
            port, image = self.single_piece()
            arm = port.inventory.arm
            ring = port.observe_mark('roughing', 3)
            self.assertIsNotNone(ring, port.marks.reason)
            measured = []

            def observe(number, colour):
                point = port.marks.observe_piece(number, colour) if reacquire else ring[:2]
                measured.append(point)
                return point

            port.observe_piece = observe
            driver = port.inventory.driver()
            truth = port.body_xy(arm.ring_xy['ring', 3])
            if reacquire:
                driver.recover_roughing(0, 2, 3)
                self.assertLess(arm.landings[-1][-1], .25)
                self.assertLess(math.dist(measured[0], truth)*1000, .1)
            else:
                with self.assertRaisesRegex(MissionMechanismError, 'tray_landing_unconfirmed'):
                    driver.recover_roughing(0, 2, 3)
                self.assertAlmostEqual(arm.landings[-1][-1], .54, places=2)
            name = 'reacquired' if reacquire else 'aim-at-ring'
            self.assertTrue(cv2.imwrite(str(self.out / (name+'.png')), image))
            self.save(name, dict(records=port.records, landings=arm.landings, piece_m=truth,
                                 aim_m=measured[0], aim_error_mm=math.dist(measured[0], truth)*1000))

    def test_recovery_rejects_unverified_neighbour_colour_or_height(self):
        for scene in [dict(neighbour=None), dict(neighbour=1), dict(shift_mm=4.), dict(cap_height=120.), {}]:
            with self.subTest(scene=scene):
                port, _ = self.single_piece(**scene)
                ring = port.observe_mark('roughing', 3)
                if 'cap_height' in scene or not scene:
                    self.assertIsNotNone(ring)
                    colour = 2 if scene else 1
                    with self.assertRaisesRegex(MissionMechanismError, 'piece_missing'):
                        port.inventory.driver().recover_roughing(0, colour, 3)
                else:
                    self.assertIsNone(ring)
                    self.assertIsNone(port.ring_offset(3))
                self.assertEqual(sum(op == 'close' for op, _ in port.inventory.arm.commands), 1)
