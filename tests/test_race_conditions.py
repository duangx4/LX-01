import unittest

from simulation.webots.mecanum.race_conditions import (
    GroundResponse, apply_lighting, ground_wheel_deltas, make_conditions, make_step_conditions,
)


class RaceConditionsTests(unittest.TestCase):
    def test_articulated_wheel_controls_share_the_seeded_draw(self):
        both = make_step_conditions(42, "both")
        fl, fr, rl, rr = both["wheel_travel_factors"]
        uniform = make_step_conditions(42, "uniform-slip")
        side = make_step_conditions(42, "side-bias")
        self.assertEqual(uniform["wheel_travel_factors"], [round((fl + fr + rl + rr) / 4, 6)] * 4)
        left, right = (fl + rl) / 2, (fr + rr) / 2
        expected = [round(value / max(left, right), 6) for value in (left, right)] * 2
        self.assertEqual(side["wheel_travel_factors"], expected)
        self.assertNotEqual(expected[0], expected[1])
        self.assertIsNone(side["lighting"])
        self.assertIsNone(uniform["lighting"])
        self.assertEqual(make_step_conditions(42, "lighting")["lighting"], both["lighting"])
        self.assertEqual(make_step_conditions(42, "lighting")["wheel_travel_factors"], [1.] * 4)
    def test_single_effects_match_combined_seed(self):
        combined = make_conditions(0)
        self.assertEqual(combined, make_conditions(0))
        self.assertNotEqual(combined["lighting"], make_conditions(-1)["lighting"])
        self.assertEqual(combined["lighting"], make_conditions(0, "lighting")["lighting"])
        self.assertEqual(combined["wheel_travel_factors"], make_conditions(0, "slip")["wheel_travel_factors"])

    def test_plant_slip_preserves_raw_signed_encoder_readout(self):
        encoders = [1.0, -2.0, 0.0, 0.5]
        self.assertEqual(encoders, ground_wheel_deltas(encoders, None))
        self.assertEqual(encoders, ground_wheel_deltas(encoders, make_conditions(42, "lighting")))
        effective = ground_wheel_deltas(encoders, make_conditions(42, "slip"))
        self.assertEqual(encoders, [1.0, -2.0, 0.0, 0.5])
        self.assertLess(effective[0], encoders[0])
        self.assertGreater(effective[1], encoders[1])
        self.assertLess(effective[1], 0)
        self.assertEqual(effective[2], 0)

    def test_one_factor_controls_keep_the_same_seeded_parameters(self):
        cfg = make_conditions(42, "full")
        self.assertEqual(make_conditions(42, "latency")["wrist"]["latency_steps"], cfg["wrist"]["latency_steps"])
        self.assertEqual(make_conditions(42, "latency")["wrist"]["shadow_floor"], 1.)
        self.assertEqual(make_conditions(42, "shadow")["wrist"]["latency_steps"], 0)
        self.assertEqual(make_conditions(42, "brake")["drive"]["strip_lateral_loss"], 0.)
        separated = GroundResponse(make_conditions(42, "lateral"))
        self.assertEqual(separated.advance((.032, 0., 0.), 0., .032), (.032, 0., 0.))

    def test_ground_response_is_local_directional_and_coasts(self):
        conditions = make_conditions(7, "drive")
        combined = make_conditions(7, "full")
        self.assertEqual(conditions["drive"], combined["drive"])
        self.assertEqual(make_conditions(7, "wrist")["wrist"], combined["wrist"])
        strip_y = conditions["drive"]["strip_world_y_m"]
        in_strip, outside = GroundResponse(conditions), GroundResponse(conditions)
        step = (.0032, -.0064, .01)
        a = in_strip.advance(step, strip_y, .032)
        b = outside.advance(step, strip_y + 1, .032)
        self.assertEqual(a[0], b[0])
        self.assertLess(abs(a[1]), abs(b[1]))
        self.assertEqual(a[2], step[2])
        self.assertEqual(GroundResponse(None).advance(step, strip_y, .032), step)
        coast = in_strip.advance((0., 0., 0.), strip_y, .032)
        self.assertGreater(coast[0], 0.)
        self.assertLess(coast[1], 0.)
        for _ in range(80):
            in_strip.advance((0., 0., 0.), strip_y, .032)
        self.assertLess(in_strip.report()["final_ground_speed_m_s"], 1e-8)
        self.assertGreater(in_strip.report()["travel_with_stationary_encoders_m"], 0.)

    def test_both_world_layouts_use_generated_sun_and_fill(self):
        for count in (1, 2):
            world = "DirectionalLight { intensity 1 }\n" * count + "Shape { }"
            self.assertEqual(apply_lighting(world, make_conditions(42, "slip")), world)
            conditions = make_conditions(42, "lighting")
            lit = apply_lighting(world, conditions)
            self.assertEqual(lit.count("DirectionalLight"), 2)
            self.assertEqual(lit.count("castShadows TRUE"), 1)
            self.assertIn(f"intensity {conditions['lighting']['fill_intensity']}", lit)
            self.assertTrue(lit.endswith("Shape { }"))
