"""Focused regressions for the changed timing and lidar contracts only."""
import math
import unittest
from simulation.webots.mecanum.core import waypoint_command,load_robot,inverse
from simulation.webots.mecanum.motion_profile import get_profile
from simulation.webots.mecanum.coverage import Coverage
from simulation.webots.mecanum.perception import ScanMap


class HandlingNavigationProfileTests(unittest.TestCase):
    def test_profiles_are_independent_and_label_assumptions(self):
        fast=get_profile("sprint");fast["joints"]["yaw"]=999
        self.assertEqual(get_profile("sprint")["joints"]["yaw"],6.4)
        self.assertEqual(get_profile()["linear_m_s"],.12)
        self.assertEqual(get_profile("sprint")["status"],"assumed_not_hardware_validated")

    def test_speed_profile_preserves_combined_edge_progress_and_wheel_limits(self):
        pose=(0.,0.,0.);goal=(1.,.5,.8)
        cmd,arrived=waypoint_command(pose,goal,linear_limit=.4,yaw_limit=.5,gain=5.)
        self.assertFalse(arrived)
        self.assertAlmostEqual(cmd[0]/goal[0],cmd[1]/goal[1])
        self.assertAlmostEqual(cmd[0]/goal[0],cmd[2]/goal[2])
        self.assertLessEqual(math.hypot(*cmd[:2]),.4+1e-9)
        self.assertLessEqual(max(map(abs,inverse(*cmd,load_robot()["params"]))),20.)

    def test_partial_scan_does_not_create_free_space_behind_sensor(self):
        c=Coverage();self.assertTrue(c.observe([math.inf]*720,(0,0,0),1.,sensor_yaw=math.pi/2,field_of_view=math.pi))
        self.assertIn((0,20),c.free)
        self.assertNotIn((0,-21),c.free)
        self.assertFalse(c.observe([math.inf]*720,(0,0,0),2.,field_of_view=0.))

    def test_scan_extrinsic_rotates_local_hits_before_translation(self):
        m=ScanMap(offset=(0,0));p=load_robot()["params"]
        self.assertTrue(m.ingest([(.3,0,0)],(0,0,0),1.,p,sensor_yaw=math.pi/2))
        self.assertTrue(m.obstacles());self.assertGreater(m.obstacles()[0].y,.28)
        self.assertLess(abs(m.obstacles()[0].x),.03)

    def test_known_station_filter_never_authorizes_free_space(self):
        m=ScanMap(offset=(0,0),known_rects=[(.2,-.05,.4,.05)])
        self.assertTrue(m.ingest([(.25,0,0)],(0,0,0),1.,load_robot()["params"]))
        self.assertEqual(m.obstacles(),())
        c=Coverage(offset=(0,0));c.observe([.25]*720,(0,0,0),1.)
        self.assertNotIn((30,0),c.free)

    def test_scan_and_coverage_fail_closed_on_bad_or_stale_data(self):
        m=ScanMap();self.assertFalse(m.healthy(1.))
        self.assertFalse(m.ingest([(math.nan,0,0)],(0,0,0),1.,load_robot()["params"]))
        c=Coverage();self.assertFalse(c.observe([math.nan]*720,(0,0,0),1.))
        self.assertFalse(c.permits((0,0,0),(.1,0,0),1.,load_robot()["params"])["allowed"])


if __name__=="__main__":unittest.main()
