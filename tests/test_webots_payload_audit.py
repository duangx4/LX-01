import importlib.util
import math
import unittest

from simulation.webots.arena.material import material_shape
HAS_OPENCV = importlib.util.find_spec("cv2") is not None
if HAS_OPENCV:
    from simulation.webots.mecanum.handling_audit import archived_payload_profile, payload_extents, payload_pair_gap


@unittest.skipUnless(HAS_OPENCV, "optional handling image dependencies not installed")
class PayloadAuditTests(unittest.TestCase):
    identity = (1, 0, 0, 0, 1, 0, 0, 0, 1)

    def test_new_and_archived_geometry(self):
        block = {"position": [0.1, 0.0, 0.166], "orientation": self.identity}
        second = dict(block, position=[0.155, 0, 0.166])
        solid = "DEF TASK_BLOCK_3 Solid { children [ " + material_shape([1,0,0]) + " ] }"
        kind, height, rings = archived_payload_profile(solid)
        self.assertEqual(kind, "preliminary_2027_fig5")
        x,y = payload_extents(block, [0,0,0], self.identity, height, rings)
        self.assertAlmostEqual(x, 0.125)
        self.assertAlmostEqual(y, 0.025)
        self.assertAlmostEqual(payload_pair_gap(block, second, height, rings)[1], 0.005)
        solid = "DEF TASK_BLOCK_3 Solid { children [ Shape { geometry Box { size .06 .06 .06 } } ] }"
        kind, height, rings = archived_payload_profile(solid)
        self.assertEqual(kind, "legacy_cube")
        self.assertAlmostEqual(payload_pair_gap(block, second, height, rings)[1], 0.055-math.sqrt(2)*0.06)

    def test_tilted_frustum_axis_projections_include_ring_heights(self):
        solid = "DEF TASK_BLOCK_1 Solid { children [ " + material_shape([1,0,0]) + " ] }"
        _, height, rings = archived_payload_profile(solid)
        c,s = math.cos(0.4), math.sin(0.4)
        block = {"position": [.15,-.08,0.166],"orientation": [c,0,s,0,1,0,-s,0,c]}
        x,y = payload_extents(block, [0,0,0], self.identity, height, rings)
        from_vertices = [block["position"][0] + s*z + c*r*math.cos(k*math.tau/48)
                         for z,r in rings for k in range(48)]
        self.assertAlmostEqual(x, max(map(abs, from_vertices)))
        self.assertAlmostEqual(y, .105)
