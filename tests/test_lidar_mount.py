import math
import unittest

from simulation.webots.mecanum.core import load_robot
from simulation.webots.mecanum.lidar_mount import DEFAULT_DEPLOY_RAD, PIVOT, extrinsics
from simulation.webots.mecanum.scene import car_node


class OffsetLidarMountTests(unittest.TestCase):
    def test_joint_sweep_matches_the_cad_offset(self):
        rest = extrinsics(0.)
        far = extrinsics(DEFAULT_DEPLOY_RAD)
        for value, expected in zip(rest, (.125350, .000508691, .040313254, math.pi/2)):
            self.assertAlmostEqual(value, expected)
        for value, expected in zip(far, (.194685606, .055544297, .040313254, math.pi)):
            self.assertAlmostEqual(value, expected)
        for angle in (0., .52, 1.1, DEFAULT_DEPLOY_RAD):
            xy = extrinsics(angle)[:2]
            self.assertAlmostEqual(math.dist(xy, PIVOT[:2]), .0625953, places=5)

    def test_only_optional_fixture_adds_a_single_moving_lidar(self):
        ordinary = car_node(load_robot(), lidar_model="stl19p")
        moving = car_node(load_robot(), lidar_model="stl19p", station_lidar=True)
        self.assertNotIn('name "lidar_deploy_motor"', ordinary)
        for device in ("navigation_lidar", "lidar_deploy_motor", "lidar_deploy_sensor"):
            self.assertEqual(moving.count('name "' + device + '"'), 1)
