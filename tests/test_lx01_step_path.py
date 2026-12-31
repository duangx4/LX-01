import tempfile
import unittest
from pathlib import Path

from simulation.webots.mecanum.lx01_parked import combine_frames
from simulation.webots.mecanum.lx01_path_audit import audit_path

WORLD = Path(__file__).resolve().parents[1] / "simulation/webots/worlds/lx01.wbt"


class StepAuditTest(unittest.TestCase):
    def test_stale_or_disagreeing_scan_cannot_move_odometry(self):
        prior = [0., .855, 1.57]
        valid = {"accepted": True, "pose": [.02, .86, 1.57], "unresolvable_m": .002}
        for third in ({"accepted": False}, {**valid, "pose": [.04, .86, 1.57]}):
            accepted, pose, _ = combine_frames([valid, valid, third], prior)
            self.assertFalse(accepted)
            self.assertEqual(pose, prior)

    def test_route_crossing_exclusion_between_legal_endpoints(self):
        header = "t_s,phase,x_m,y_m,truth_yaw\n"
        with tempfile.TemporaryDirectory() as temp:
            folder = Path(temp)
            trace = folder / "mobile_path.csv"
            trace.write_text(header + "0,init,1.05335,1.05,0\n1,garage,1.05335,1.05,0\n", encoding="utf8")
            park = audit_path(folder, WORLD)
            self.assertTrue(park["returned"])
            self.assertFalse(park["violations"])
            trace.write_text(header + "0,init,1.05335,1.05,0\n10,park,0,0,0\n20,garage,1.05335,1.05,0\n", encoding="utf8")
            verdict = audit_path(folder, WORLD)
            self.assertTrue(verdict["returned"])
            self.assertIn("forbidden:forbidden_ne", verdict["violations"])
            self.assertFalse(verdict["ok"])
