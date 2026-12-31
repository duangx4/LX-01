import json
from pathlib import Path
import tempfile
import unittest

from simulation.webots.mecanum.lx01_cargo_audit import audit_cargo
from simulation.webots.mecanum.lx01_pick import SEATS
from simulation.webots.mecanum.lx01_pick_scene import prepare_mobile_world
from simulation.webots.mecanum.lx01_release_audit import audit_release


class CargoReplayTest(unittest.TestCase):
    def test_task_palette_creates_one_free_body_per_requested_colour(self):
        webots = Path(__file__).resolve().parents[1] / "simulation/webots"
        with tempfile.TemporaryDirectory() as directory:
            run = Path(directory)
            world = prepare_mobile_world(webots, run, 42, revised_step=True, items=3, batches=2,
                                         task_code="546+312+654+231")
            scene = world.read_text(encoding="utf8")
            self.assertIn('physicsDisableTime 8', scene)
            for colour in (4, 5, 6):
                self.assertEqual(scene.count(f'name "free code {colour}"'), 1)
            self.assertIn('DEF PICK_MATERIAL Solid { name "free code 4"', scene)
            self.assertEqual(scene.count('density -1 mass .040'), 3)
            self.assertNotIn('DEF MATERIAL_', scene)
            self.assertIn('DEF PICK_SOURCE Solid', scene)
            self.assertTrue((run / "controllers/lx01_turntable/lx01_turntable.py").is_file())
            single = prepare_mobile_world(webots, run / "single", 42, revised_step=True)
            self.assertNotIn('physicsDisableTime', single.read_text(encoding="utf8"))

    def test_tracks_three_separate_materials_across_the_actuator_window(self):
        order = (3, 1, 2)
        with tempfile.TemporaryDirectory() as temp:
            folder = Path(temp)
            commands = []
            steps = []
            for i, code in enumerate(order * 2):
                close = 1. + i
                opening = close + .1
                support = "tray" if i < 3 else "bench"
                for t, angle in ((close, 0.), (opening, .16)):
                    commands.append(dict(device="arm_grip", method="setPosition", time_s=t, value=angle))
                for k in range(5):
                    steps.append(dict(t=opening-(4-k)*.004, material_code=code,
                                      material_contacts=["left_jaw","right_jaw",support],
                                      material_world_m=[0,0,.120], support_points_world_m={support:[[0,0,.090]]}))
            def save(name, rows):
                (folder / (name + ".jsonl")).write_text("".join(json.dumps(r)+"\n" for r in rows), encoding="utf8")
            save("mobile_actuators", commands)
            save("mobile_trace", steps)
            release = audit_release(folder, True, order=order)
            self.assertTrue(release["ok"])
            self.assertFalse(audit_release(folder, True, order=(1,2,3))["ok"])
            positions = {str(c): dict(in_tray_m=[*SEATS[i],.033], tilt_deg=0.) for i,c in enumerate(order)}
            trace = [dict(t=3.1 + .05*i, body_world_m=[-.05*i, .98, 0.], items=positions) for i in range(19)]
            save("cargo_trace", trace)
            self.assertTrue(audit_cargo(folder, order, release)["ok"])
            bad = dict(positions)
            bad["2"] = dict(in_tray_m=[0.,0.,.12], tilt_deg=45.)
            trace[3] = {**trace[3], "items": bad}
            save("cargo_trace", trace)
            self.assertIn("material_left_assigned_seat", audit_cargo(folder, order, release)["violations"])
            del trace[3:6]
            save("cargo_trace", trace)
            self.assertIn("missing_loaded_motion_samples", audit_cargo(folder, order, release)["violations"])
