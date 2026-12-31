"""LX-01 tray contact pairing and signed start/brake loading."""
import math
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest

from simulation.webots.mecanum.lx01_pick import Bench
from simulation.webots.mecanum.lx01_pick_scene import payload_conditions, prepare_pick_world


WEBOTS = Path(__file__).resolve().parents[1] / "simulation/webots"


class PayloadTest(unittest.TestCase):
    def test_seeded_contact_is_local_to_tray_and_workpiece(self):
        payload = payload_conditions(42)
        self.assertEqual(payload, payload_conditions(42))
        self.assertNotEqual(payload, payload_conditions(8))
        self.assertLessEqual(math.hypot(*payload["drop_offset_tray_m"]), 0.00040)
        with tempfile.TemporaryDirectory() as path:
            root = Path(path)
            seeded = prepare_pick_world(WEBOTS, root / "seeded", payload).read_text(encoding="utf-8")
            plain = prepare_pick_world(WEBOTS, root / "plain").read_text(encoding="utf-8")
        self.assertNotIn("payload_tray", plain)
        self.assertIn('trayContactMaterial "payload_tray"', seeded)
        self.assertIn(f'material1 "item" material2 "payload_tray" coulombFriction [{payload["seat_friction"]:.12g}]', seeded)
        self.assertIn('material1 "grip" material2 "item" coulombFriction [0.85]', seeded)

    def test_start_brake_apply_equal_opposite_loads_to_both_free_items(self):
        calls = [[], []]
        def free_item(record):
            return SimpleNamespace(
                addForce=lambda v, relative: record.append((v, relative)),
                getOrientation=lambda: [1, 0, 0, 0, 1, 0, 0, 0, 1],
            )

        material, neighbor = [free_item(record) for record in calls]
        payload = payload_conditions(8)
        bench = SimpleNamespace(
            payload=payload, material=material, neighbor=neighbor, dt=4,
            seat=lambda _: [0, 0, 0.033], body_xyz=lambda _: [0, 0, 0.033],
            ids={"tray"}, step=lambda: None, result={"loaded_cycles": []},
        )
        Bench.exercise_loaded_seat(bench, 1)
        self.assertEqual(calls[0], calls[1])
        applied = [row[0][0] for row in calls[0]]
        expected = 0.04 * payload["chassis_acceleration_m_s2"]
        self.assertEqual(applied, [-expected] * 50 + [expected] * 50)
        self.assertTrue(all(not relative for _, relative in calls[0]))
        phases = bench.result["loaded_cycles"][0]["phases"]
        self.assertEqual([row["phase"] for row in phases], ["accelerate", "cruise", "brake", "settle"])
        self.assertTrue(all(row["support_steps"] == row["steps"] for row in phases))


if __name__ == "__main__":
    unittest.main()
