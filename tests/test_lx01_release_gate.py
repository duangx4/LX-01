import json
from pathlib import Path
import tempfile
import unittest

from simulation.webots.mecanum.lx01_release_audit import audit_release


class ReleaseGateTests(unittest.TestCase):
    def audit(self, commands, observations, bench=False, *, retrieve=False):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder)
            rows = ({"device": "arm_grip", "method": "setPosition", "time_s": t, "value": v}
                    for t, v in commands)
            (path / "mobile_actuators.jsonl").write_text("".join(json.dumps(r)+"\n" for r in rows))
            (path / "mobile_trace.jsonl").write_text("".join(json.dumps(r)+"\n" for r in observations))
            return audit_release(path, bench, retrieve=retrieve)

    @staticmethod
    def window(open_t, support):
        bottom = .120 if support == "tray" else .090 if support == "bench" else 0.
        return [{"t": open_t-i*.004, "material_contacts": ["left_jaw", "right_jaw", support],
                 "material_world_m": [0, 0, .030 + bottom],
                 "support_points_world_m": {support: [[0, 0, bottom]]}} for i in range(4, -1, -1)]

    def test_two_handoffs_use_intended_support_at_command(self):
        commands = [(0, .16), (.1, 0), (.2, .16), (.3, 0), (.4, .16)]
        for support, bench in [("floor", False), ("bench", True)]:
            traces = self.window(.2, "tray") + self.window(.4, support)
            self.assertTrue(self.audit(commands, traces, bench)["ok"])
            wrong = self.audit(commands, traces, not bench)
            self.assertFalse(wrong["ok"])
            self.assertIn("release_2:intended_support_missing", wrong["violations"])

    def test_contact_after_actual_open_or_along_rim_does_not_count(self):
        commands = [(0, .16), (.1, 0), (.2, .01)]
        for case, violation in [("late", "intended_support_missing"), ("rim", "bottom_support_unproven"),
                                ("jaw", "bilateral_grip_missing"), ("trace_gap", "missing_pre_open_steps")]:
            rows = self.window(.2, "tray")
            if case == "late":
                rows[-1]["material_contacts"].remove("tray")
                rows.append(self.window(.204, "tray")[-1])
            elif case == "rim":
                rows[-1]["support_points_world_m"]["tray"][0][2] += .025
            elif case == "jaw":
                rows[-2]["material_contacts"].remove("left_jaw")
            else:
                del rows[-2]
            result = self.audit(commands, rows)
            self.assertFalse(result["safe"])
            self.assertIn("release_1:"+violation, result["violations"])

    def test_inhibited_offload_is_safe_and_incomplete(self):
        commands = [(0, .16), (.1, 0), (.2, .16), (.3, 0)]
        rows = self.window(.2, "tray") + self.window(.4, "tray")
        for sample in rows[-5:]:
            sample["material_contacts"].remove("tray")
        result = self.audit(commands, rows)
        self.assertEqual(result["release_count"], 1)
        self.assertTrue(result["safe"] and result["held_abort"])
        self.assertFalse(result["complete"] or result["ok"])

    def test_retrieval_needs_unassisted_rest_and_an_unassisted_lift(self):
        commands = [(.1, 0), (.2, .16), (.3, 0), (.4, .16), (.7, 0), (1., .16)]
        floor = [{"t": .4+i*.004, "material_contacts": ["floor"], "material_world_m": [0, 0, .03]}
                 for i in range(1, 51)]
        lift = [{"t": .7+i*.004, "material_contacts": ["left_jaw", "right_jaw"], "material_world_m": [0, 0, .09]}
                for i in range(1, 51)]
        for rest, held, passed in [(floor, lift, True), (floor[1:], lift, False), (floor, lift[1:], False)]:
            observations = self.window(.2, "tray") + self.window(.4, "floor") + rest + held + self.window(1., "floor")
            self.assertEqual(self.audit(commands, observations, retrieve=True)["ok"], passed)
