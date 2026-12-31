import unittest

import numpy as np

from simulation.webots.mecanum.wrist_camera import WristCamera
from simulation.webots.mecanum.race_conditions import make_conditions


class WristCameraTest(unittest.TestCase):
    def test_delayed_pixels_and_joints_share_time_and_old_frames_are_rejected(self):
        settings = make_conditions(42, "wrist")["wrist"]
        camera = WristCamera(settings, 80)
        image = np.full((20, 80, 3), 200, np.uint8)
        for i in range(settings["latency_steps"] + 1):
            now = i * .032
            camera.capture(now, image, {"yaw": i})
        capture, shaded, joints = camera.read(now)
        self.assertEqual((capture, joints["yaw"]), (0., 0))
        self.assertLess(shaded[0, 0, 0], shaded[0, -1, 0])
        self.assertEqual(shaded[0, -1, 0], 200)
        self.assertTrue(np.all(image == 200))
        self.assertIsNone(camera.read(now, after=.001))
        self.assertIsNone(camera.read(.16))
        self.assertIsNone(camera.read(-.1))
