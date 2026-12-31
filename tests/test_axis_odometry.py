import math
import unittest

from simulation.webots.mecanum.axis_odometry import AxisOdometry


class AxisOdometryTests(unittest.TestCase):
    def test_learns_from_parked_fixes_with_rotated_body_and_mixed_motion(self):
        model = AxisOdometry()
        x, y = 0., 0.
        model.observe((x, y))
        for forward, lateral, yaw in ((1., 0., 0.), (0., 1., math.pi/2), (-.8, .4, .5)):
            c, s = math.cos(yaw), math.sin(yaw)
            delta = (c*forward - s*lateral, s*forward + c*lateral)
            self.assertEqual(model.predict(delta, yaw, 1., active=False), delta)
            x += c*.87*forward - s*1.07*lateral
            y += s*.87*forward + c*1.07*lateral
            model.observe((x, y))
        self.assertAlmostEqual(model.scales[0], .87)
        self.assertAlmostEqual(model.scales[1], 1.07)
        self.assertAlmostEqual(model.predict((1., 0.), math.pi/2, .95, active=True)[0], 1.07)
        self.assertAlmostEqual(model.predict((1., 0.), math.pi/2, .95, active=False)[0], .95)

    def test_forward_only_excitation_keeps_scalar_fallback(self):
        model = AxisOdometry()
        model.observe((0., 0.))
        for i in range(1, 6):
            model.predict((.4, 0.), 0., 1., active=True)
            model.observe((.36*i, 0.))
        self.assertIsNone(model.scales)
        self.assertEqual(model.predict((0., 1.), 0., .9, active=True), (0., .9))
