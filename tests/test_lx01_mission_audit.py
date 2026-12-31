import json
from pathlib import Path
import tempfile
import unittest

from raspberry_pi.task_plan import competition_task
from simulation.webots.mecanum.lx01_mission_audit import handoffs, stack_settling


class StackingEvidenceTests(unittest.TestCase):
    task = competition_task("213+312+312+231")

    def test_second_layer_uses_lower_colour_not_second_roughing_ring(self):
        handoff = list(handoffs(self.task))
        self.assertEqual(len(handoff), 24)
        self.assertEqual([event["material_id"] for event in handoff[-3:]], [9, 7, 8])
        self.assertEqual([event["mark"][1] for event in handoff[-3:]], [0., -.15, .15])
        self.assertEqual([event["support"] for event in handoff[-3:]], ["stack_base_3", "stack_base_1", "stack_base_2"])

    def test_two_visible_layers_need_two_distinct_bodies_and_real_support(self):
        with tempfile.TemporaryDirectory() as tmp:
            out = Path(tmp, "stack_trace.jsonl")
            rows = []
            for colour, ring in zip(self.task["batches"][0], self.task["staging_slots"][0]):
                y = .15 * (ring - 2)
                for i in range(150):
                    rows.append(dict(t=i*.004, lower_id=colour, upper_id=colour+6,
                                     lower_node_id=colour+100, upper_node_id=colour+106,
                                     lower=[-1.125, y, .03], upper=[-1.125, y, .09], tilt_deg=0.,
                                     upper_contacts=[f"stack_base_{colour}"],
                                     base_floor_points=[[-1.125, y, 0.]], between=[[-1.125, y, .060]]))

            def measured():
                out.write_text("".join(json.dumps(row)+"\n" for row in rows), encoding="utf8")
                return stack_settling(out, self.task)["ok"]

            self.assertTrue(measured())
            for row in rows[:150]:
                row["upper_node_id"] = row["lower_node_id"]
            self.assertFalse(measured())
            for row in rows[:150]:
                row["upper_node_id"] = row["lower_node_id"] + 6
                row["between"] = []
            self.assertFalse(measured())
