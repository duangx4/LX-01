import math
import unittest

from simulation.webots.mecanum.handling import Arm, nearest_joint_angle, retrieve_slot_pose, slot_pose
from simulation.webots.mecanum.motion_profile import get_profile


class RetrieveSlotTest(unittest.TestCase):
    rates = get_profile("arm-sprint")["joints"]
    q = {"yaw": -.52, "tray": 0., "reach": .20, "lift": .12}

    def test_hard_stops_and_equivalent_angles(self):
        for current in (-3., 3.):
            bounded = nearest_joint_angle(math.pi, current, Arm.LIMITS["yaw"])
            self.assertAlmostEqual(bounded, math.copysign(math.pi, current))
        near_stop = math.radians(179)
        self.assertAlmostEqual(nearest_joint_angle(near_stop, -3.1, Arm.LIMITS["yaw"]), near_stop)

    def test_three_distinct_slots_arrive_at_each_grasp_site(self):
        for sign in (-1,1):
            angle = sign*math.radians(110)
            for slot in range(3):
                for start in (-6.2, 0., 6.2):
                    (x,y), tray = slot_pose(slot, angle, start, Arm.LIMITS["tray"])
                    actual = tray+math.pi+slot*math.tau/3
                    self.assertAlmostEqual(x, -.04+.052*math.cos(actual))
                    self.assertAlmostEqual(y, .052*math.sin(actual))
                    self.assertLessEqual(abs(tray), 6.3)
                    self.assertAlmostEqual(math.degrees(math.atan2(y,x)), sign*139.8, delta=.15)

    def test_next_ring_and_measured_turntable_rate_can_change_side(self):
        def side(degrees, rates):
            d = math.radians(degrees)
            xy = (.26*math.cos(d), .26*math.sin(d))
            (x,y),_ = retrieve_slot_pose(0, xy, self.q, Arm.LIMITS, rates)
            return math.copysign(1,y)
        self.assertEqual(side(179, self.rates), 1)
        self.assertEqual(side(-179, self.rates), -1)
        # With the tray already at the opposite access point, a slower tray
        # can take longer to switch sides than the arm saves on the next leg.
        self.q = dict(self.q, tray=slot_pose(0, -math.radians(110), 0., Arm.LIMITS["tray"])[1])
        self.assertEqual(side(179, self.rates), 1)
        self.assertEqual(side(179, dict(self.rates, tray=.2)), -1)

    def test_opt_in_profile(self):
        self.assertFalse(get_profile("race-park").get("tray_lookahead", False))
        self.assertTrue(get_profile("race-slot")["tray_lookahead"])
