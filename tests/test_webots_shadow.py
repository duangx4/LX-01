"""Use the fixed Webots pickup frames and archived centres to regress shadow handling."""
import importlib.util
import json
import math
from pathlib import Path
import unittest
from zipfile import ZipFile


@unittest.skipUnless(importlib.util.find_spec("cv2"), "handling image dependencies required")
class WristShadowTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        import cv2
        import numpy as np

        records = Path(__file__).parent / "records" / "2026-12-05-LX01-赛场扰动"
        report = json.loads((records / "shadow_replay.json").read_text(encoding="utf-8"))
        cls.frames = []
        with ZipFile(records / "shadow-inputs.zip") as archive:
            for row in report["frames"]:
                data = archive.read(report["run"] + "/" + row["image"])
                frame = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR)
                cls.frames.append((row, frame))

    @staticmethod
    def shadow(image, center, angle):
        import numpy as np

        y, x = np.indices(image.shape[:2])
        radians = math.radians(angle)
        distance = (x - center[0]) * math.cos(radians) + (y - center[1]) * math.sin(radians)
        gain = .35 + .65 * np.clip((distance + 15) / 30, 0, 1)
        return np.rint(image * gain[:, :, None]).astype(np.uint8)

    def test_clear_and_shadowed_first_candidate_tracks_the_archived_cap(self):
        from simulation.webots.mecanum.vision import detect_blocks

        self.assertEqual(len(self.frames), 12)
        for row, frame in self.frames:
            center = row["reference_center_px"]
            for angle in (None, 0, 45, 90, 157, 225, 270):
                with self.subTest(frame=row["image"], angle=angle):
                    image = frame if angle is None else self.shadow(frame, center, angle)
                    hits = detect_blocks(image, row["color_code"])
                    self.assertTrue(hits)
                    tolerance = 1e-6 if angle is None else 1.
                    self.assertLessEqual(math.dist(hits[0]["center_px"], center), tolerance)

    def test_absent_colours_in_the_shadowed_pickup_scene(self):
        from simulation.webots.mecanum.vision import detect_blocks

        for row, frame in self.frames:
            image = self.shadow(frame, row["reference_center_px"], 0)
            # This archived task has red, black and light blue materials.
            for code in (2, 3, 4):
                with self.subTest(frame=row["image"], code=code):
                    self.assertEqual(detect_blocks(image, code), [])


    def test_roughing_refine_tracks_cap_when_sidewall_is_the_largest_flat_patch(self):
        import cv2
        import numpy as np
        from simulation.webots.mecanum.vision import detect_blocks

        source = Path(__file__).parent / "records" / "2026-12-05-LX01-粗加工侧壁误识"
        frame = cv2.imdecode(np.frombuffer((source / "b1_roughing_pick_6_refine.png").read_bytes(),
                                           np.uint8), cv2.IMREAD_COLOR)
        # Independent offline projection in run 20261205-100420-85e9082d at
        # 35.200 s, using the judge's settled material, chassis pose and wrist joints.
        # The old sidewall estimate (456.42, 308.12) missed the connector by 13.9 mm.
        hits = detect_blocks(frame, 6)
        self.assertTrue(hits)
        self.assertLess(math.dist(hits[0]["center_px"], (466.786, 313.972)), 1.)
