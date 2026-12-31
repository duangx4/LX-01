import importlib.util
import math
import re
import unittest
from collections import Counter
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

from simulation.webots.arena.material import material_collision, material_geometry, material_shape


def parse_mesh(text):
    point_text = re.search(r"\bpoint\s*\[(.*?)\]", text, re.S).group(1)
    face_text = re.search(r"\bcoordIndex\s*\[(.*?)\]", text, re.S).group(1)
    points = [tuple(map(float, p.split())) for p in point_text.split(",")]
    faces = [tuple(map(int, f.split())) for f in face_text.split(",")]
    assert all(len(face) == 4 and face[-1] == -1 for face in faces)
    return points, [face[:3] for face in faces]


class PreliminaryMaterialTests(unittest.TestCase):
    def test_figure_five_dimensions_and_scaled_world(self):
        for height in [0.06, 0.09]:
            with self.subTest(height=height):
                p, _ = parse_mesh(material_geometry(height))
                levels = sorted(set(round(z, 10) for _, _, z in p))
                self.assertEqual(len(levels), 4)
                for z, dz, r in zip(levels, [0, 8, 52, 60], [25, 25, 15, 15]):
                    self.assertAlmostEqual(z, height * (dz / 60 - 0.5))
                    radius = max(math.hypot(x, y) for x, y, h in p if abs(h-z)<1e-10)
                    self.assertAlmostEqual(radius, height * r / 60)
                self.assertIn(material_geometry(height), material_shape([0.9, 0.2, 0.2], height=height))

    def test_closed_shell_and_outward_faces(self):
        p, faces = parse_mesh(material_geometry())
        directed = Counter()
        volumes = []
        for i, j, k in faces:
            self.assertEqual(len({i, j, k}), 3)
            directed.update([(i, j), (j, k), (k, i)])
            a, b, c = [p[index] for index in (i, j, k)]
            ab = [b[v]-a[v] for v in range(3)]
            ac = [c[v]-a[v] for v in range(3)]
            normal = (ab[1]*ac[2]-ab[2]*ac[1], ab[2]*ac[0]-ab[0]*ac[2],
                      ab[0]*ac[1]-ab[1]*ac[0])
            signed = sum(v*n for v,n in zip(a, normal))
            self.assertGreater(signed, 0)
            volumes.append(signed / 6)
        self.assertTrue(all(n == 1 and directed[(j, i)] == 1 for (i, j), n in directed.items()))
        # Bottom and top cylinders plus frustum, compared against the circular solid.
        exact = math.pi * (0.008*(0.025**2+0.015**2) +
                           0.044*(0.025**2+0.025*0.015+0.015**2)/3)
        self.assertLess(abs(sum(volumes) / exact - 1), 0.003)

    def test_invalid_height(self):
        for invalid in [0, -0.06, math.inf, math.nan]:
            with self.subTest(height=invalid), self.assertRaises(ValueError):
                material_geometry(invalid)

    def test_collision_collars_meet_the_frustum_at_the_drawing_heights(self):
        for height in (0.06, 0.09):
            with self.subTest(height=height):
                scale = height / 0.06
                collision = material_collision(height)
                points, _ = parse_mesh(collision)
                edges = sorted(set(round(z, 9) for _, _, z in points))
                self.assertEqual(len(edges), 2)
                collars = re.findall(
                    r"Pose\s*\{\s*translation\s+0\s+0\s+(\S+)\s+children\s*\[\s*"
                    r"Cylinder\s*\{\s*radius\s+(\S+)\s+height\s+(\S+)\s*\}", collision)
                self.assertEqual(len(collars), 2)
                for i, (center, radius, length) in enumerate(sorted(
                        (tuple(map(float, row)) for row in collars))):
                    self.assertAlmostEqual(length, 0.008 * scale)
                    self.assertAlmostEqual(radius, (0.025, 0.015)[i] * scale)
                    self.assertAlmostEqual(center, (-0.026, 0.026)[i] * scale)
                    self.assertAlmostEqual(edges[i], center + (0.5, -0.5)[i] * length)
                    ring = [math.hypot(x, y) for x, y, z in points if abs(z - edges[i]) < 1e-9]
                    self.assertAlmostEqual(max(ring), radius)

    @unittest.skipUnless(importlib.util.find_spec("cv2"), "optional handling image dependencies not installed")
    def test_initial_load_and_replenishment_create_the_same_dynamic_material(self):
        from simulation.webots.arena.model import load_config
        from simulation.webots.arena.world import build_world
        from simulation.webots.mecanum.grasp_adapter import GraspAdapter
        from simulation.webots.mecanum.manipulation_scene import augment
        from simulation.webots.mecanum.scene import fixture_layout

        layout, obstacles = fixture_layout(load_config())
        codes = (1, 5, 6)
        world = augment(build_world(layout, obstacles, config_sha256="test"),
                        layout, Path("task.png"), codes)
        supervisor = Mock()
        supervisor.getFromDef.return_value.getPosition.return_value = [-1, -1, 0]
        rig = SimpleNamespace(layout=layout, s=supervisor, scene={"handling": {"material_codes": codes}})
        additions = supervisor.getRoot().getField("children").importMFNodeFromString
        self.assertEqual(GraspAdapter(rig, None).replenish(), [7, 11, 12])
        self.assertEqual(additions.call_count, 3)
        for code, call in zip(codes, additions.call_args_list):
            new_id = code + 6
            index, node = call.args
            self.assertEqual(index, -1)
            self.assertIn("physics Physics {", node)
            self.assertIn("boundingObject " + material_collision(), node)
            self.assertIn(material_shape(layout.colors[str(code)]["rgb"]), node)
            initial = node.replace(f"TASK_BLOCK_{new_id}", f"TASK_BLOCK_{code}")
            initial = initial.replace(f'task_block_{new_id}"', f'task_block_{code}"')
            initial = initial.replace(f'block_latch_{new_id}"', f'block_latch_{code}"')
            self.assertIn(initial, world)

    @unittest.skipUnless(importlib.util.find_spec("cv2"), "optional handling image dependencies not installed")
    def test_round_caps_in_recorded_wrist_images(self):
        import cv2
        from simulation.webots.mecanum.vision import detect_blocks

        folder = Path(__file__).parent / "records/2026-12-04-LX01-Webots"
        # Downward camera at 550 mm, observing the top of the 120 mm stack.
        stacked_radius = .015 * 640 / (2 * math.tan(1.3 / 2) * (.55 - .12))
        for filename, code, radius, target in (
            ("black_wrist.png", 5, None, (498, 150)),
            ("stack_red_wrist.png", 1, stacked_radius, (476, 318)),
        ):
            with self.subTest(filename=filename):
                image = cv2.imread(str(folder / filename))
                hits = detect_blocks(image, code, expected_cap_radius_px=radius)
                self.assertTrue(any(math.dist(hit["center_px"], target) < 2 for hit in hits))
        single = cv2.imread(str(folder / "red_lower_only.png"))
        self.assertFalse(detect_blocks(single, 1, expected_cap_radius_px=stacked_radius))
