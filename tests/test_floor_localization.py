import math
import unittest
from types import SimpleNamespace

import cv2
import numpy as np

from simulation.webots.mecanum.floor_localization import FloorLocalization


class FloorLocalizationTests(unittest.TestCase):
    def setUp(self):
        marker = SimpleNamespace(bounds=(-.30, -.10, .24, .30))
        far = SimpleNamespace(bounds=(2., 2., 3., 3.))
        layout = SimpleNamespace(forbidden_blocks=[marker], start_stop_zones=[],
                                 staging=far, roughing=far)
        self.localizer = FloorLocalization(layout)
        self.q = {'yaw': 0., 'lift': .12, 'reach': 0.}
        self.fov = 1.30
        self.image = np.zeros((480, 640, 3), np.uint8)

    def test_partial_edge_corrects_only_observed_axis(self):
        # A yellow patch spanning the viewport. Its physical x=.24 boundary
        # is observed, while neither end along y is in the frame.
        focal = 320/math.tan(self.fov/2)
        row = round(239.5-(.24-.06)*focal/(.55-.0006))
        self.image[row:] = cv2.cvtColor(np.uint8([[[32, 73, 192]]]), cv2.COLOR_HSV2BGR)[0, 0]
        self.localizer.rects['forbidden'] = [(-2., -2., .24, 2.)]
        fixed = self.localizer.observe(self.image, self.fov, self.q, (.03, .015, 0.))
        self.assertLess(abs(fixed[0]), .007)
        self.assertEqual(fixed[1:], (.015, 0.))
        self.assertEqual(self.localizer.axis_updates, [1, 0])

    def test_uniform_image_provides_no_map_constraints(self):
        for colour in ((127, 127, 127), (65, 180, 183)):
            self.image[:] = colour
            prior = (.020, -.014, .02)
            self.assertEqual(self.localizer.observe(self.image, self.fov, self.q, prior), prior)
        self.assertEqual(self.localizer.axis_updates, [0, 0])

    def test_stops_on_four_unavailable_moving_frames(self):
        base = (0., 0., 0.)
        for image in (self.image, None, self.image):
            self.localizer.predict(base, (.011, 0., 0.))
            self.localizer.observe(image, self.fov, self.q, base)
        self.localizer.predict(base, (.010, 0., 0.))
        with self.assertRaisesRegex(RuntimeError, 'navigation_camera_unavailable'):
            self.localizer.observe(None, self.fov, self.q, base)

    def test_textured_unmatched_and_stationary_frames_do_not_stop(self):
        base = (0., 0., 0.)
        for _ in range(6):
            self.localizer.observe(self.image, self.fov, self.q, base)
        for _ in range(2):
            for _ in range(3):
                self.localizer.predict(base, (.011, 0., 0.))
                self.localizer.observe(self.image, self.fov, self.q, base)
            textured = self.image.copy()
            textured[:, 320:] = 220
            self.localizer.predict(base, (.010, 0., 0.))
            self.localizer.observe(textured, self.fov, self.q, base)
        self.assertEqual(self.localizer.axis_updates, [0, 0])
        self.assertEqual(self.localizer.unusable_moving_frames, 0)

    def test_excludes_unassociated_edges_and_wheel_scale_outliers(self):
        evidence = [[], []]
        bounds = self.localizer.rects['forbidden']
        self.localizer._match_edge(((.35, -.05), (.35, .2)), bounds, evidence)
        self.localizer._match_edge(((.24, .5), (.24, .8)), bounds, evidence)
        self.localizer._match_edge(((.24, 0.), (.24, .03)), bounds, evidence)
        self.assertEqual(evidence, [[], []])
        self.localizer._update_scale(0, .01, 0.)
        self.localizer._update_scale(0, 2., .1)
        self.assertEqual(self.localizer.distance_scale, 1.)

    def test_two_camera_positions_calibrate_metric_travel(self):
        self.localizer._update_scale(1, .2, .10)
        self.localizer._update_scale(1, .29, .20)
        self.assertLess(self.localizer.distance_scale, 1.)
        base, raw = (1., 1., .2), (1., 1.1, .22)
        pose = self.localizer.predict(base, raw)
        self.assertAlmostEqual(pose[1], 1.+.1*self.localizer.distance_scale)
        self.assertEqual(pose[2], raw[2])
