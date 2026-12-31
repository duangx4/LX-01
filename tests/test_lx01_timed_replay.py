import json
import math
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from simulation.webots.mecanum import lx01_replay_matrix as matrix
from simulation.webots.mecanum.lx01_pick import SEATS
from simulation.webots.mecanum.lx01_timed_replay import planar_estimate, replay, _cargo, _stacks


class TimedReplayTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.folder = Path(temp.name)
        self.meta = dict(run_id='sample', scene_seed=42, task_code_fixture='213+312+312+231',
                         items=3, batches=2, destination='competition_floor', status='passed')
        self.save('run_meta', self.meta)
        self.commands = [dict(seq=i, device='arm_grip', method='setPosition', value=v, time_s=t)
                         for i, (t, v) in enumerate([(0., .16), (.004, 0.), (.048, .16)], 1)]
        self.save('mobile_actuators', self.commands)
        self.steps = []
        for i in range(1, 34):
            contacts = ['left_jaw', 'right_jaw'] if i <= 12 else []
            if i == 2:
                contacts.append('raw_table')
            if i >= 8:
                contacts.append('tray')
            self.steps.append(dict(t=i*.004, phase='test', material_code=2, material_id=2,
                                   material_contacts=contacts, material_world_m=[0., 0., .114],
                                   support_points_world_m={'tray': [[0., 0., .084]]}))
        self.save('mobile_trace', self.steps)
        self.cargo = [dict(t=.064, items={}), dict(t=.128, items={
            '2': dict(in_tray_m=[*SEATS[0], .033], tilt_deg=0.)})]
        self.save('cargo_trace', self.cargo)

    def save(self, name, data):
        if isinstance(data, list):
            (self.folder / (name+'.jsonl')).write_text(''.join(json.dumps(r)+'\n' for r in data), encoding='utf8')
        else:
            (self.folder / (name+'.json')).write_text(json.dumps(data), encoding='utf8')

    def test_deadline_includes_only_fully_observed_handoffs(self):
        for t, count in [(.003, 0), (.047, 0), (.048, 0), (.068, 0), (.127999, 0), (.128, 1), (.129, 1)]:
            with self.subTest(t=t):
                r = replay(self.folder, t)
                self.assertEqual(r['summary']['handoffs'], count)
                self.assertIsNone(r['summary']['official_total'])
                self.assertEqual(len(r['events']), 24)
                self.assertEqual(r['pixels']['missing'], ['frame_index'])
                self.assertEqual('open_s' in r['events'][0], t >= .048)
                self.assertEqual('jaw_free_s' in r['events'][0], t >= .068)
                self.assertIn('close_s', r['events'][1]['missing'])
        missing = replay(self.folder, .128)['summary']['first_missing']
        self.assertEqual(missing['batch'], 1)
        self.assertEqual(missing['slot'], 1)
        self.assertEqual(missing['station'], 'tray')
        self.assertIn('close_s', missing['missing'])

    def test_suffix_and_final_verdict_cannot_supply_or_cancel_evidence(self):
        before = replay(self.folder, .128)
        self.save('mission_audit', dict(ok=True, handoffs=[{}]*24))
        self.save('result', dict(ok=False, display_frames=[dict(time_s=.132, image='not-an-image')]))
        self.save('run_meta', dict(self.meta, status='failed'))
        self.steps[-1]['phase'] = 'garage'
        self.save('mobile_trace', self.steps)
        after = replay(self.folder, .128)
        for key in ('events', 'summary', 'last'):
            self.assertEqual(before[key], after[key])
        self.assertEqual(after['pixels']['readbacks'], 0)

    def test_future_cargo_cannot_rescue_missing_release_support(self):
        self.steps[10]['support_points_world_m'] = {}
        self.save('mobile_trace', self.steps)
        self.assertEqual(replay(self.folder, .044)['summary']['handoffs'], 0)
        with self.assertRaisesRegex(ValueError, 'bottom_support_unproven'):
            replay(self.folder, .128)

    def test_wrong_identity_and_wrong_seat(self):
        self.steps[4]['material_id'] = 8
        self.save('mobile_trace', self.steps)
        with self.assertRaisesRegex(ValueError, 'physical piece'):
            replay(self.folder, .128)
        self.steps[4]['material_id'] = 2
        self.save('mobile_trace', self.steps)
        self.cargo[1]['items']['2']['in_tray_m'] = [*SEATS[1], .033]
        self.save('cargo_trace', self.cargo)
        with self.assertRaisesRegex(ValueError, 'off seat'):
            replay(self.folder, .128)

    def test_duplicate_out_of_order_and_missing_steps(self):
        for t in (.008, .004, .016, float('nan')):
            self.steps[2]['t'] = t
            self.save('mobile_trace', self.steps)
            with self.subTest(t=t), self.assertRaises(ValueError):
                replay(self.folder, .128)

    def test_invalid_command_sequences(self):
        for changes in (dict(seq=2), dict(time_s=.004), dict(time_s=0.), dict(value=0.)):
            self.save('mobile_actuators', self.commands[:2]+[dict(self.commands[2], **changes)])
            with self.subTest(changes=changes), self.assertRaises(ValueError):
                replay(self.folder, .128)

    def test_bad_cutoff_and_truncated_trace(self):
        for cutoff in (True, -1., 0., math.inf, math.nan, .136):
            with self.subTest(cutoff=cutoff), self.assertRaises(ValueError):
                replay(self.folder, cutoff)

    def test_table_three_diameter_and_tangent_boundaries(self):
        for limit, inside, tangent in zip((1.5, 4, 7.5, 12.5, 17.5, 22.5),
                                          (15, 10, 7, 5, 3, 1), (10, 7, 5, 3, 1, 0)):
            self.assertEqual(planar_estimate(limit-.0001)['points'], inside)
            self.assertEqual(planar_estimate(limit)['points'], tangent)
        with self.assertRaises(ValueError):
            planar_estimate(math.nan)

    def test_flat_position_follows_drift_but_not_retrieval(self):
        event = dict(material_id=2, jaw_free_s=.04, next_grip_s=.128, station='rough',
                     support='floor', mark=(.15, -1.125))
        rows = [dict(t=t, items={'2': dict(world_m=[x, -1.125, .030], tilt_deg=0.)})
                for t, x in ((.064, .152), (.128, .151), (.192, .30))]
        self.save('cargo_trace', rows)
        _cargo(self.folder, .192, [event])
        self.assertEqual(event['planar']['ring'], 1)
        self.assertEqual(event['last_observed_s'], .128)
        self.assertAlmostEqual(event['peak_error_mm'], 2.)

    def test_display_rejects_early_duplicate_and_incorrect_pixels(self):
        import cv2
        from raspberry_pi.task_display import render_task

        code = self.meta['task_code_fixture']
        frames = [dict(time_s=.004, event='confirmed', piece=None, text=code, picks=0, places=0,
                       image='task_display_00.png'),
                  dict(time_s=.032, event='raw_pick', piece=2, text=code, picks=1, places=0,
                       image='task_display_01.png')]
        for i, frame in enumerate(frames):
            self.assertTrue(cv2.imwrite(str(self.folder/frame['image']), render_task(code, i)))
        self.save('result', dict(display_frames=frames))
        self.assertEqual(replay(self.folder, .031)['pixels']['picks'], 0)
        self.assertEqual(replay(self.folder, .032)['pixels']['picks'], 1)
        self.assertEqual(replay(self.folder, .032)['summary']['tray_deposits'], 0)
        for t in (.004, .020):
            self.save('result', dict(display_frames=[frames[0], dict(frames[1], time_s=t)]))
            with self.assertRaises(ValueError):
                replay(self.folder, .128)
        self.save('result', dict(display_frames=frames))
        self.assertTrue(cv2.imwrite(str(self.folder/frames[1]['image']), render_task(code, 2)))
        with self.assertRaisesRegex(ValueError, 'display contradicts'):
            replay(self.folder, .128)

    def test_resume_requires_matching_inputs_and_intact_verified_output(self):
        dest = self.folder / 'checkpoints'

        def worker(folder, cutoff, path):
            path.write_text(json.dumps(dict(pixels=dict(missing=[]))), encoding='utf8')
            return 0, None, {}

        with patch.object(matrix, '_measure', side_effect=worker) as measure:
            first, path, reused = matrix.run_one(self.folder, .128, dest)
            self.assertFalse(reused)
            self.assertEqual(first['replay_status'], 'verified')
            self.assertTrue(matrix.run_one(self.folder, .128, dest)[2])
            path.write_text('{', encoding='utf8')
            self.assertFalse(matrix.run_one(self.folder, .128, dest)[2])
            self.assertFalse(matrix.run_one(self.folder, .132, dest)[2])
            self.save('run_meta', dict(self.meta, scene_seed=43))
            self.assertFalse(matrix.run_one(self.folder, .128, dest)[2])
            self.assertEqual(measure.call_count, 4)

    def test_failed_replay_keeps_reason_and_is_retried(self):
        with patch.object(matrix, '_measure', return_value=(2, 'truncated', {})) as measure:
            for _ in range(2):
                row, path, reused = matrix.run_one(self.folder, .128, self.folder/'results')
                self.assertFalse(reused)
                self.assertEqual(row['replay_status'], 'failed')
                self.assertEqual(json.loads(path.read_text(encoding='utf8'))['error'], 'truncated')
            self.assertEqual(measure.call_count, 2)

    def test_stack_requires_last_sample_and_two_distinct_physical_nodes(self):
        event = dict(colour=3, material_id=9, support='stack_base_3', jaw_free_s=.1, mark=(-1.125, 0))
        rows = [dict(t=.1+i*.004, lower_id=3, upper_id=9, lower_node_id=30, upper_node_id=90,
                     lower=[-1.125, 0., .03], upper=[-1.125, 0., .09], tilt_deg=0.,
                     upper_contacts=['stack_base_3'], base_floor_points=[[0., 0., 0.]],
                     between=[[0., 0., .060]]) for i in range(1, 151)]
        self.save('stack_trace', rows)
        for t, verified in ((.699, False), (.700, True)):
            trial = event.copy()
            _stacks(self.folder, t, [trial])
            self.assertEqual('stack_verified_s' in trial, verified)
        rows[0]['lower_node_id'] = 90
        self.save('stack_trace', rows)
        with self.assertRaisesRegex(ValueError, 'reused'):
            _stacks(self.folder, .700, [event])
