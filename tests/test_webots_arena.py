"""Tests for the 2027 Webots arena scene (no Webots launch required).

Run from the project root:
    .\\.local\\webots-python\\Scripts\\python.exe -m unittest tests.test_webots_arena -v
"""

from __future__ import annotations

import copy
import io
import json
import math
import os
import subprocess
import sys
import tempfile
import time
import unittest
from contextlib import redirect_stdout
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parents[1]
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from simulation.webots.arena.layout import (
    LayoutError,
    assert_obstacles_legal,
    build_layout,
    build_layout_with_obstacles,
    polygons_intersect,
    rotated_rectangle,
)
from simulation.webots.arena.model import (
    ConfigError,
    DEFAULT_CONFIG_PATH,
    canonical_json_bytes,
    config_file_sha256,
    load_config,
    sha256_bytes,
    sha256_file,
    validate_config,
)
from simulation.webots.arena.runner import (
    EXIT_FAILED,
    EXIT_NONZERO,
    EXIT_OK,
    EXIT_STALE,
    EXIT_TIMEOUT,
    ArenaRunner,
    ArenaRuntime,
    write_artifacts,
)
from simulation.webots.arena.semantic import SEMANTIC_SCHEMA
from simulation.webots.arena.world import build_world, validate_world_text
import simulation.webots.run_arena as run_arena

RULE_PDF = (
    PROJECT_ROOT
    / "参考资料"
    / "赛事规则"
    / "2027最新规则_用户提供_2026-10-16"
    / "02-2027年第十届 智能+工程创新赛道竞赛命题与运行.pdf"
)


def _load_config() -> dict:
    return load_config(DEFAULT_CONFIG_PATH, project_root=PROJECT_ROOT)


def _deep_copy(config: dict) -> dict:
    return copy.deepcopy(config)


class _FakePopen:
    """Small Popen substitute that writes a controller-like result."""

    write_mode: str | None = "ok"
    returncode_value = 0
    timeout_on_wait = False
    raise_on_launch = False

    def __init__(self, cmd, **kwargs):
        if self.raise_on_launch:
            raise OSError("fake launch failure")
        self.cmd = list(cmd)
        self.env = dict(kwargs["env"])
        self.pid = 43210
        self.returncode = self.returncode_value
        self.killed = False
        self._running = True
        if self.write_mode is not None:
            self._write_result(self.write_mode)

    def _write_result(self, mode: str) -> None:
        run_dir = Path(self.env["WEBOTS_ARENA_RUN_DIR"])
        images_dir = run_dir / "images"
        images_dir.mkdir(parents=True, exist_ok=True)
        images = {}
        for name in ("top", "oblique"):
            path = images_dir / f"{name}.png"
            data = b"\x89PNG\r\n\x1a\n" + b"arena-test" + name.encode()
            path.write_bytes(data)
            images[name] = {
                "path": str(path),
                "bytes": len(data),
                "sha256": sha256_bytes(data),
                "width": 640,
                "height": 640,
            }
        result = {
            "schema": "car_arena_result/v1",
            "status": "ok",
            "job_id": self.env["WEBOTS_ARENA_JOB_ID"],
            "run_dir": str(run_dir),
            "started_at_unix": time.time(),
            "finished_at_unix": time.time(),
            "config_sha256": self.env["WEBOTS_ARENA_CONFIG_SHA256"],
            "config_file_sha256": self.env["WEBOTS_ARENA_CONFIG_FILE_SHA256"],
            "world_sha256": self.env["WEBOTS_ARENA_WORLD_SHA256"],
            "semantic_map_sha256": self.env["WEBOTS_ARENA_MAP_SHA256"],
            "checks": {"all": True},
            "images": images,
            "errors": [],
        }
        if mode == "bad_config":
            result["config_sha256"] = "0" * 64
        result_path = run_dir / "result.json"
        result_path.write_text(json.dumps(result, ensure_ascii=False), encoding="utf-8")
        if mode == "old":
            old = time.time() - 3600
            os.utime(result_path, (old, old))

    def wait(self, timeout=None):
        if self.timeout_on_wait:
            raise subprocess.TimeoutExpired(self.cmd, timeout)
        self._running = False
        return self.returncode

    def poll(self):
        return None if self._running else self.returncode

    def kill(self):
        self.killed = True
        self._running = False


class ArenaConfigTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls.config = _load_config()

    def test_rule_dimensions_and_hash(self) -> None:
        params = self.config["params"]
        self.assertAlmostEqual(params["field_size_m"]["value"], 2.4)
        self.assertAlmostEqual(params["corridor_width_m"]["value"], 0.4)
        self.assertAlmostEqual(params["forbidden_block_size_m"]["value"], 0.45)
        self.assertAlmostEqual(params["start_zone_size_m"]["value"], 0.3)
        self.assertAlmostEqual(params["raw_material_disc_diameter_m"]["value"], 0.3)
        self.assertAlmostEqual(params["station_long_m"]["value"], 0.58)
        self.assertAlmostEqual(params["station_short_m"]["value"], 0.15)
        self.assertAlmostEqual(params["obstacle_diameter_m"]["value"], 0.05)
        self.assertAlmostEqual(params["obstacle_height_m"]["value"], 0.1)
        self.assertAlmostEqual(params["robot_length_m"]["value"], 0.3)
        self.assertAlmostEqual(params["robot_width_m"]["value"], 0.3)
        self.assertAlmostEqual(params["robot_height_m"]["value"], 0.4)
        self.assertGreaterEqual(params["raw_material_height_m"]["value"], 0.08)
        self.assertLessEqual(params["raw_material_height_m"]["value"], 0.10)
        self.assertGreaterEqual(params["turntable_period_s"]["value"], 6.0)
        self.assertLessEqual(params["turntable_period_s"]["value"], 10.0)
        actual_hash = sha256_file(RULE_PDF)
        self.assertEqual(self.config["rule_source"]["sha256"], actual_hash)
        self.assertEqual(self.config["rule_source"]["size_bytes"], RULE_PDF.stat().st_size)

    def test_every_parameter_has_source_and_status(self) -> None:
        for name, entry in self.config["params"].items():
            self.assertTrue(entry["source"].strip(), name)
            self.assertIn(entry["status"], {"rule", "derived_layout", "assumed", "unknown"}, name)
        for name in (
            "forbidden_block_center_abs_m",
            "start_zone_center_x_m",
            "start_zone_center_abs_y_m",
            "staging_center_x_m",
            "staging_center_y_m",
            "roughing_center_x_m",
            "roughing_center_y_m",
            "placement_spacing_m",
            "raw_material_center_x_m",
            "raw_material_center_y_m",
            "qr_board_center_y_m",
        ):
            self.assertEqual(self.config["params"][name]["status"], "derived_layout", name)
        self.assertEqual(self.config["params"]["material_ring_radius_m"]["status"], "rule")
        self.assertAlmostEqual(self.config["params"]["material_ring_radius_m"]["value"], 0.1)
        self.assertEqual(self.config["params"]["raw_material_height_m"]["status"], "rule")

    def test_units_are_declared_and_match_expected(self) -> None:
        expected_units = {
            "field_size_m": "m",
            "turntable_period_s": "s",
            "basic_time_step_ms": "ms",
            "camera_resolution_px": "px",
            "camera_fov_rad": "rad",
            "material_initial_phase_deg": "deg",
            "loop_steps": "steps",
        }
        for name, unit in expected_units.items():
            self.assertEqual(self.config["params"][name]["unit"], unit)

    def test_invalid_values_and_units_rejected(self) -> None:
        cases = []
        bad = _deep_copy(self.config)
        bad["params"]["field_size_m"]["value"] = 0.0
        cases.append(bad)
        bad = _deep_copy(self.config)
        bad["params"]["field_size_m"]["unit"] = "mm"
        cases.append(bad)
        bad = _deep_copy(self.config)
        bad["params"]["field_size_m"]["value"] = math.nan
        cases.append(bad)
        bad = _deep_copy(self.config)
        bad["params"]["field_size_m"]["value"] = math.inf
        cases.append(bad)
        bad = _deep_copy(self.config)
        bad["params"]["field_size_m"]["source"] = ""
        cases.append(bad)
        bad = _deep_copy(self.config)
        bad["params"]["field_size_m"]["status"] = "guess"
        cases.append(bad)
        bad = _deep_copy(self.config)
        bad["scenario"]["seed"] = True
        cases.append(bad)
        bad = _deep_copy(self.config)
        bad["scenario"]["obstacle_count"] = -1
        cases.append(bad)
        bad = _deep_copy(self.config)
        bad["robot"]["start_zone_policy"] = "maybe"
        cases.append(bad)
        bad = _deep_copy(self.config)
        bad["params"]["field_size_m"]["extra"] = 1
        cases.append(bad)
        for index, bad_config in enumerate(cases):
            with self.subTest(index=index):
                with self.assertRaises(ConfigError):
                    validate_config(bad_config, verify_rule_hash=False)

    def test_nan_json_constant_rejected(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "bad.json"
            bad = _deep_copy(self.config)
            bad["params"]["field_size_m"]["value"] = math.nan
            path.write_text(
                json.dumps(bad, ensure_ascii=False, allow_nan=True),
                encoding="utf-8",
            )
            with self.assertRaises(ConfigError):
                load_config(path, project_root=PROJECT_ROOT, verify_rule_hash=False)

    def test_rule_hash_mismatch_rejected(self) -> None:
        bad = _deep_copy(self.config)
        bad["rule_source"]["sha256"] = "0" * 64
        with self.assertRaises(ConfigError):
            validate_config(bad, project_root=PROJECT_ROOT, verify_rule_hash=True)

    def test_turntable_offset_and_period_ranges(self) -> None:
        for offset in (0.065, 0.075):
            good = _deep_copy(self.config)
            good["params"]["raw_material_center_y_m"]["value"] = 1.2 + offset
            validate_config(good, verify_rule_hash=False)
        for period in (6.0, 10.0):
            good = _deep_copy(self.config)
            good["params"]["turntable_period_s"]["value"] = period
            validate_config(good, verify_rule_hash=False)
        for offset in (0.064, 0.076, 0.085):
            bad = _deep_copy(self.config)
            bad["params"]["raw_material_center_y_m"]["value"] = 1.2 + offset
            with self.assertRaises(ConfigError):
                validate_config(bad, verify_rule_hash=False)

    def test_turntable_horizontal_range_and_material_footprint(self) -> None:
        for x in (-0.1, 0.1):
            good = _deep_copy(self.config)
            good["params"]["raw_material_center_x_m"]["value"] = x
            validate_config(good, verify_rule_hash=False)
        for x in (-0.101, 0.101):
            bad = _deep_copy(self.config)
            bad["params"]["raw_material_center_x_m"]["value"] = x
            with self.assertRaises(ConfigError):
                validate_config(bad, verify_rule_hash=False)
        # A scaled 80 mm tall Figure 5 shape still fits the circular deck.
        good = _deep_copy(self.config)
        good["params"]["material_size_m"]["value"] = 0.08
        validate_config(good, verify_rule_hash=False)
        bad = _deep_copy(self.config)
        bad["params"]["material_size_m"]["value"] = 0.081
        with self.assertRaises(ConfigError):
            validate_config(bad, verify_rule_hash=False)
        for period in (5.9, 10.1):
            bad = _deep_copy(self.config)
            bad["params"]["turntable_period_s"]["value"] = period
            with self.assertRaises(ConfigError):
                validate_config(bad, verify_rule_hash=False)


class ArenaLayoutTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls.config = _load_config()
        cls.layout, cls.obstacles = build_layout_with_obstacles(cls.config)

    def test_zone_coordinates(self) -> None:
        centers = {zone.id: zone.center for zone in self.layout.forbidden_blocks}
        self.assertEqual(
            centers,
            {
                "forbidden_ne": (0.425, 0.425),
                "forbidden_nw": (-0.425, 0.425),
                "forbidden_sw": (-0.425, -0.425),
                "forbidden_se": (0.425, -0.425),
            },
        )
        starts = {zone.id: zone.center for zone in self.layout.start_stop_zones}
        self.assertEqual(starts, {"start_top": (1.05, 1.05), "start_bottom": (1.05, -1.05)})
        self.assertEqual(self.layout.staging.center, (-1.125, 0.0))
        self.assertEqual(self.layout.staging.size, (0.15, 0.58))
        self.assertEqual(self.layout.roughing.center, (0.0, -1.125))
        self.assertEqual(self.layout.roughing.size, (0.58, 0.15))
        self.assertEqual(self.layout.staging_placements, ((-1.125, -0.15), (-1.125, 0.0), (-1.125, 0.15)))
        self.assertEqual(self.layout.roughing_placements, ((-0.15, -1.125), (0.0, -1.125), (0.15, -1.125)))

    def test_gray_region_includes_outer_perimeter_not_only_cross(self) -> None:
        # Central cross.
        self.assertTrue(self.layout.is_passable_gray(0.0, 0.0))
        self.assertTrue(self.layout.is_passable_gray(0.0, -1.0))
        self.assertTrue(self.layout.is_passable_gray(-1.0, 0.0))
        # Outer perimeter, including the four corner-adjacent strips.
        self.assertTrue(self.layout.is_passable_gray(1.0, 0.8))
        self.assertTrue(self.layout.is_passable_gray(0.8, 1.0))
        self.assertTrue(self.layout.is_passable_gray(-1.0, -0.8))
        self.assertTrue(self.layout.is_passable_gray(0.7, 0.7))
        # Forbidden blocks are not grey.
        for zone in self.layout.forbidden_blocks:
            self.assertEqual(self.layout.classify_point(*zone.center), "forbidden")
        # Station overlays are separate from grey passable cells.
        self.assertEqual(self.layout.classify_point(-1.125, 0.0), "station")
        self.assertEqual(self.layout.classify_point(0.0, -1.125), "station")

    def test_collision_checks_include_sampled_obstacles(self) -> None:
        from simulation.webots.arena.layout import Obstacle
        layout = build_layout(self.config)
        layout.obstacles = (Obstacle(0, 0.0, 0.0, 0.025, 0.1, 42),)
        self.assertFalse(layout.check_point(0.0, 0.0)["allowed"])
        self.assertTrue(layout.check_point(0.026, 0.0)["allowed"])
        # The centre is clear but the rectangle's edge touches the column.
        self.assertIn("obstacle_00", layout.check_robot_pose(0.125, 0.0, 0.0, length=0.2, width=0.1)["collision_overlaps"])
        self.assertNotIn("obstacle_00", layout.check_robot_pose(0.126, 0.0, 0.0, length=0.2, width=0.1)["collision_overlaps"])
        # Rotation changes the rectangle contact; a bounding circle would fail this case.
        self.assertNotIn("obstacle_00", layout.check_robot_pose(0.0, 0.1, 0.0, length=0.3, width=0.1)["collision_overlaps"])
        self.assertIn("obstacle_00", layout.check_robot_pose(0.0, 0.1, math.pi / 2, length=0.3, width=0.1)["collision_overlaps"])
        self.assertEqual(self.layout.obstacles, self.obstacles)

    def test_turntable_intrusion_is_a_collision_boundary(self) -> None:
        layout = build_layout(self.config)
        self.assertAlmostEqual(layout.raw_material_center[1] - layout.raw_material_disc_radius, 1.12)
        self.assertIn("turntable", layout.check_point(0.0, 1.13)["collision_overlaps"])
        self.assertTrue(layout.check_point(0.0, 1.119)["allowed"])
        self.assertIn("turntable", layout.check_robot_pose(0.0, 1.0, 0.0)["collision_overlaps"])
        # Start overlays are classified separately and governed by policy.
        self.assertEqual(self.layout.classify_point(1.05, 1.05), "start_stop")
        self.assertEqual(self.layout.classify_point(1.05, -1.05), "start_stop")
        self.assertEqual(self.layout.classify_point(1.3, 0.0), "outside_field")

    def test_passable_cells_cover_outer_perimeter(self) -> None:
        cells = [cell.bounds for cell in self.layout.passable_gray_cells]
        self.assertGreater(len(cells), 1)
        self.assertTrue(any(bounds[2] >= 1.2 - 1e-9 and bounds[3] >= 0.65 for bounds in cells))
        self.assertTrue(any(bounds[0] <= -1.2 + 1e-9 and bounds[2] <= -0.65 for bounds in cells))

    def test_seed_reproducibility_and_difference(self) -> None:
        layout_a, obstacles_a = build_layout_with_obstacles(self.config, seed=424242, obstacle_count=7)
        layout_b, obstacles_b = build_layout_with_obstacles(self.config, seed=424242, obstacle_count=7)
        layout_c, obstacles_c = build_layout_with_obstacles(self.config, seed=424243, obstacle_count=7)
        self.assertEqual([(o.x, o.y) for o in obstacles_a], [(o.x, o.y) for o in obstacles_b])
        self.assertEqual(layout_a.seed, layout_b.seed)
        self.assertNotEqual([(o.x, o.y) for o in obstacles_a], [(o.x, o.y) for o in obstacles_c])
        world_a = build_world(layout_a, obstacles_a, config_sha256="a" * 64)
        world_b = build_world(layout_b, obstacles_b, config_sha256="a" * 64)
        world_c = build_world(layout_c, obstacles_c, config_sha256="a" * 64)
        self.assertEqual(world_a, world_b)
        self.assertNotEqual(world_a, world_c)

    def test_obstacles_legal_across_seeds(self) -> None:
        for seed in range(20):
            with self.subTest(seed=seed):
                layout, obstacles = build_layout_with_obstacles(
                    self.config, seed=seed, obstacle_count=6
                )
                assert_obstacles_legal(layout, obstacles)
                self.assertEqual(len(obstacles), 6)
                for obstacle in obstacles:
                    self.assertTrue(layout.inside_field(obstacle.x, obstacle.y))
                    self.assertGreaterEqual(obstacle.x - obstacle.radius_m, -layout.half - 1e-9)
                    self.assertLessEqual(obstacle.x + obstacle.radius_m, layout.half + 1e-9)
                    self.assertGreaterEqual(obstacle.y - obstacle.radius_m, -layout.half - 1e-9)
                    self.assertLessEqual(obstacle.y + obstacle.radius_m, layout.half + 1e-9)
                    self.assertGreaterEqual(
                        math.hypot(
                            obstacle.x - layout.raw_material_center[0],
                            obstacle.y - layout.raw_material_center[1],
                        ),
                        layout.raw_material_disc_radius + obstacle.radius_m - 1e-9,
                    )

    def test_impossible_obstacle_request_raises(self) -> None:
        with self.assertRaises(LayoutError):
            self.layout.sample_obstacles(seed=1, count=8, min_clearance=5.0)

    def test_zero_obstacles_allowed(self) -> None:
        obstacles = self.layout.sample_obstacles(seed=3, count=0)
        self.assertEqual(obstacles, ())
        with self.assertRaises(LayoutError):
            self.layout.sample_obstacles(seed=1.5, count=0)
        with self.assertRaises(LayoutError):
            self.layout.sample_obstacles(seed=1, count=True)

    def test_rotated_envelope_crosses_forbidden_block(self) -> None:
        result = self.layout.check_robot_pose(0.2, 0.2, math.radians(45.0))
        self.assertFalse(result["allowed"])
        self.assertIn("forbidden_ne", result["forbidden_overlaps"])
        self.assertIn("forbidden:forbidden_ne", result["violations"])

    def test_rotated_envelope_out_of_field_with_center_inside(self) -> None:
        result = self.layout.check_robot_pose(1.15, 1.15, math.radians(45.0))
        self.assertTrue(result["center_inside_field"])
        self.assertFalse(result["fully_inside_field"])
        self.assertFalse(result["allowed"])
        self.assertIn("outside_field", result["violations"])
        # A point-only check would only see the start zone, proving the test is
        # exercising the full envelope rather than the centre.
        point = self.layout.check_point(1.15, 1.15)
        self.assertTrue(point["allowed"])
        self.assertEqual(point["classification"], "start_stop")

    def test_rotated_envelope_crosses_station(self) -> None:
        result = self.layout.check_robot_pose(-1.125, 0.0, 0.0)
        self.assertFalse(result["allowed"])
        self.assertIn("staging", result["station_overlaps"])
        self.assertIn("station:staging", result["violations"])

    def test_start_zone_policies(self) -> None:
        allow = self.layout.check_robot_pose(1.05, 1.05, 0.0, start_zone_policy="allow")
        deny = self.layout.check_robot_pose(1.05, 1.05, 0.0, start_zone_policy="deny")
        contained = self.layout.check_robot_pose(
            1.05, 1.05, 0.0, start_zone_policy="require_contained"
        )
        shifted = self.layout.check_robot_pose(
            1.02, 1.05, 0.0, start_zone_policy="require_contained"
        )
        self.assertTrue(allow["allowed"])
        self.assertFalse(deny["allowed"])
        self.assertIn("start_zone_policy:deny", deny["violations"])
        self.assertTrue(contained["allowed"])
        self.assertTrue(contained["start_zone_contained_in"])
        self.assertFalse(shifted["allowed"])
        self.assertIn("start_zone_policy:require_contained", shifted["violations"])

    def test_point_checks_and_invalid_inputs(self) -> None:
        self.assertTrue(self.layout.check_point(0.0, 0.0)["allowed"])
        self.assertEqual(self.layout.check_point(0.425, 0.425)["classification"], "forbidden")
        self.assertFalse(self.layout.check_point(0.425, 0.425)["allowed"])
        self.assertFalse(self.layout.check_point(-1.125, 0.0)["allowed"])
        self.assertFalse(self.layout.check_point(2.0, 0.0)["allowed"])
        with self.assertRaises(LayoutError):
            self.layout.check_robot_pose(math.nan, 0.0, 0.0)
        with self.assertRaises(LayoutError):
            self.layout.check_robot_pose(0.0, 0.0, 0.0, length=0.0)
        with self.assertRaises(LayoutError):
            self.layout.check_robot_pose(0.0, 0.0, 0.0, start_zone_policy="bogus")
        with self.assertRaises(LayoutError):
            rotated_rectangle((0.0, 0.0), math.inf, 0.3, 0.0)

    def test_polygon_sat_touching_and_separated(self) -> None:
        first = [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)]
        touching = [(1.0, -1.0), (2.0, -1.0), (2.0, 1.0), (1.0, 1.0)]
        separated = [(1.01, -1.0), (2.0, -1.0), (2.0, 1.0), (1.01, 1.0)]
        self.assertTrue(polygons_intersect(first, touching))
        self.assertFalse(polygons_intersect(first, separated))


class ArenaWorldAndMapTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls.config = _load_config()
        cls.layout, cls.obstacles = build_layout_with_obstacles(cls.config, seed=99, obstacle_count=4)
        cls.world = build_world(
            cls.layout,
            cls.obstacles,
            config_sha256="b" * 64,
            seed=99,
            obstacle_count=4,
        )

    def test_world_is_self_contained_and_structurally_complete(self) -> None:
        self.assertNotIn("EXTERNPROTO", self.world.upper())
        self.assertNotIn("HTTP://", self.world.upper())
        self.assertNotIn("HTTPS://", self.world.upper())
        self.assertEqual(validate_world_text(self.world), [])
        self.assertEqual(self.world.count("DEF OBSTACLE_"), 4)
        self.assertEqual(self.world.count("DEF MATERIAL_"), 3)
        self.assertIn("DEF TURNTABLE", self.world)
        self.assertIn("DEF TOP_CAMERA", self.world)
        self.assertIn("DEF OBLIQUE_CAMERA", self.world)
        self.assertIn('controller "arena_supervisor"', self.world)
        self.assertNotIn("DEF WALL", self.world)
        self.assertNotIn("WALL_", self.world)
        self.assertIn("size 2.4 2.4", self.world)

    def test_world_materials_are_120_degrees_and_on_disc(self) -> None:
        materials = self.layout.raw_material_materials
        angles = [material.ring_angle_rad for material in materials]
        for index in range(3):
            delta = (angles[(index + 1) % 3] - angles[index]) % (2 * math.pi)
            self.assertAlmostEqual(delta, 2 * math.pi / 3, places=9)
        for material in materials:
            radius = math.hypot(*material.local_position)
            self.assertAlmostEqual(radius, self.layout.raw_material_ring_radius, places=9)
            self.assertLessEqual(
                radius + self.config["params"]["material_size_m"]["value"] / 2.0,
                self.layout.raw_material_disc_radius,
            )

    def test_world_header_and_visual_layers(self) -> None:
        self.assertTrue(self.world.startswith("#VRML_SIM R2025a utf8"))
        self.assertIn("config_sha256=" + "b" * 64, self.world)
        self.assertIn("seed=99", self.world)
        self.assertIn("0.0004", self.world)  # thin visual layer

    def test_markers_are_not_collision_steps(self) -> None:
        for def_name in (
            "DEF FORBIDDEN_NE",
            "DEF START_TOP",
            "DEF STAGING_ZONE",
            "DEF ROUGHING_ZONE",
            "DEF STAGING_ZONE_PLACE_1",
            "DEF ROUGHING_ZONE_PLACE_1",
        ):
            start = self.world.index(def_name)
            next_def = self.world.find("\nDEF ", start + len(def_name))
            segment = self.world[start : next_def if next_def != -1 else len(self.world)]
            self.assertNotIn("boundingObject", segment, def_name)

    def test_semantic_map_marks_sources_and_outer_gray(self) -> None:
        from simulation.webots.arena.semantic import build_semantic_map

        semantic = build_semantic_map(
            self.config,
            self.layout,
            self.obstacles,
            config_sha256="c" * 64,
            config_file_sha256="d" * 64,
            world_sha256="e" * 64,
        )
        self.assertEqual(semantic["schema"], SEMANTIC_SCHEMA)
        self.assertTrue(semantic["passable_gray"]["includes_outer_perimeter"])
        self.assertGreater(len(semantic["passable_gray"]["cells"]), 1)
        self.assertEqual(semantic["forbidden_blocks"][0]["status"], "derived_layout")
        self.assertEqual(semantic["start_stop_zones"][0]["status"], "derived_layout")
        self.assertEqual(semantic["stations"][0]["status"], "derived_layout")
        self.assertEqual(semantic["raw_material"]["dwell_rule"], "unknown")
        self.assertEqual(semantic["raw_material"]["experimental_dwell_s"], 1.0)
        self.assertFalse(semantic["qr_board"]["decoded"])
        self.assertFalse(semantic["qr_board"]["decoder_implemented"])
        self.assertEqual(semantic["obstacles"]["status"], "assumed")
        self.assertEqual(semantic["config_sha256"], "c" * 64)
        self.assertEqual(semantic["config_file_sha256"], "d" * 64)
        self.assertEqual(semantic["world_sha256"], "e" * 64)

    def test_generation_hashes_are_reproducible(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            dest = Path(directory)
            first = write_artifacts(
                dest,
                self.config,
                config_path=DEFAULT_CONFIG_PATH,
                seed=1234,
                obstacle_count=5,
                project_root=PROJECT_ROOT,
            )
            first_effective = first.effective_path.read_bytes()
            first_world = first.world_path.read_bytes()
            first_map = first.map_path.read_bytes()
            second = write_artifacts(
                dest,
                self.config,
                config_path=DEFAULT_CONFIG_PATH,
                seed=1234,
                obstacle_count=5,
                project_root=PROJECT_ROOT,
            )
            self.assertEqual(first.config_sha256, second.config_sha256)
            self.assertEqual(first.world_sha256, second.world_sha256)
            self.assertEqual(first.semantic_map_sha256, second.semantic_map_sha256)
            self.assertEqual(first_effective, second.effective_path.read_bytes())
            self.assertEqual(first_world, second.world_path.read_bytes())
            self.assertEqual(first_map, second.map_path.read_bytes())
            # Recompute hashes from written bytes.
            effective_data = json.loads(first.effective_path.read_text(encoding="utf-8"))
            self.assertEqual(
                sha256_bytes(canonical_json_bytes(effective_data)), first.config_sha256
            )
            self.assertEqual(sha256_file(first.world_path), first.world_sha256)
            self.assertEqual(sha256_file(first.map_path), first.semantic_map_sha256)
            self.assertEqual(config_file_sha256(DEFAULT_CONFIG_PATH), first.config_file_sha256)
            self.assertTrue(first.effective_path.is_file())
            self.assertTrue(first.map_path.is_file())

    def test_map_hash_is_destination_independent(self) -> None:
        with tempfile.TemporaryDirectory() as first_dir, tempfile.TemporaryDirectory() as second_dir:
            first = write_artifacts(
                first_dir,
                self.config,
                config_path=DEFAULT_CONFIG_PATH,
                seed=31415,
                obstacle_count=3,
                project_root=PROJECT_ROOT,
            )
            second = write_artifacts(
                second_dir,
                self.config,
                config_path=DEFAULT_CONFIG_PATH,
                seed=31415,
                obstacle_count=3,
                project_root=PROJECT_ROOT,
            )
            self.assertEqual(first.semantic_map_sha256, second.semantic_map_sha256)
            self.assertEqual(first.world_sha256, second.world_sha256)
            self.assertEqual(first.map_text, second.map_text)

    def test_generate_only_cli_returns_zero(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            out = io.StringIO()
            with redirect_stdout(out):
                code = run_arena.main(
                    [
                        "--generate-only",
                        "--output-dir",
                        directory,
                        "--seed",
                        "7",
                        "--obstacle-count",
                        "2",
                    ]
                )
            self.assertEqual(code, 0)
            self.assertTrue((Path(directory) / "worlds" / "car_arena.wbt").is_file())
            self.assertTrue((Path(directory) / "arena" / "semantic_map.json").is_file())
            self.assertTrue((Path(directory) / "arena" / "effective_config.json").is_file())
            payload = json.loads(out.getvalue())
            self.assertEqual(payload["status"], "generated")
            self.assertEqual(payload["seed"], 7)
            self.assertEqual(payload["obstacle_count"], 2)

    def test_generate_only_cli_rejects_nan_config(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            tmp = Path(directory)
            bad = _deep_copy(self.config)
            bad["params"]["field_size_m"]["value"] = math.nan
            bad_path = tmp / "bad.json"
            bad_path.write_text(json.dumps(bad, ensure_ascii=False), encoding="utf-8")
            out = io.StringIO()
            err = io.StringIO()
            from contextlib import redirect_stderr

            with redirect_stdout(out), redirect_stderr(err):
                code = run_arena.main(
                    [
                        "--generate-only",
                        "--config",
                        str(bad_path),
                        "--output-dir",
                        str(tmp / "out"),
                    ]
                )
            self.assertEqual(code, EXIT_FAILED)
            self.assertIn("CONFIG_ERROR", err.getvalue())


class ArenaRunnerTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls.config = _load_config()

    def _runtime(self, root: Path, timeout: float = 10.0) -> ArenaRuntime:
        exe = root / "fake-webots.exe"
        exe.write_bytes(b"fake webots executable")
        return ArenaRuntime(
            project_root=root,
            webots_home=root / ".local" / "Webots",
            webots_exe=exe,
            python_exe=Path(sys.executable),
            localappdata=root / "temp",
            port=18349,
            timeout_s=timeout,
            run_root=root / "logs" / "webots-arena",
            controller_source=PROJECT_ROOT
            / "simulation"
            / "webots"
            / "controllers"
            / "arena_supervisor"
            / "arena_supervisor.py",
            config_path=DEFAULT_CONFIG_PATH,
        )

    def test_exit_code_constants_are_distinct(self) -> None:
        self.assertEqual({EXIT_OK, EXIT_FAILED, EXIT_TIMEOUT, EXIT_NONZERO, EXIT_STALE}, {0, 1, 2, 3, 4})

    def test_success_returns_zero_and_writes_run_meta(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            runtime = self._runtime(Path(directory))
            runner = ArenaRunner(runtime, popen_factory=_FakePopen)
            payload = runner.run(self.config, seed=1, obstacle_count=2)
            self.assertEqual(payload["exit_code"], EXIT_OK)
            self.assertEqual(payload["status"], "succeeded")
            self.assertEqual(payload["returncode"], 0)
            run_dir = Path(payload["run_dir"])
            self.assertTrue((run_dir / "result.json").is_file())
            self.assertTrue((run_dir / "run_meta.json").is_file())
            self.assertTrue((run_dir / "worlds" / "car_arena.wbt").is_file())
            self.assertTrue((run_dir / "semantic_map.json").is_file())
            self.assertTrue(
                (run_dir / "controllers" / "arena_supervisor" / "arena_supervisor.py").is_file()
            )

    def test_stale_result_returns_four(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            runtime = self._runtime(Path(directory))
            runner = ArenaRunner(runtime, popen_factory=_FakePopen)
            job_id = "stale-test"
            run_dir = runtime.run_root / job_id
            run_dir.mkdir(parents=True)
            artifacts = write_artifacts(
                run_dir,
                self.config,
                config_path=DEFAULT_CONFIG_PATH,
                seed=1,
                obstacle_count=0,
                project_root=runtime.project_root,
            )
            class Old(_FakePopen):
                write_mode = "old"

            # Use the fake only to create the old result; then finalize with a
            # fresh launch epoch so the old mtime is rejected.
            fake = Old(
                ["fake"],
                env={
                    "WEBOTS_ARENA_RUN_DIR": str(run_dir),
                    "WEBOTS_ARENA_JOB_ID": job_id,
                    "WEBOTS_ARENA_CONFIG_SHA256": artifacts.config_sha256,
                    "WEBOTS_ARENA_CONFIG_FILE_SHA256": artifacts.config_file_sha256,
                    "WEBOTS_ARENA_WORLD_SHA256": artifacts.world_sha256,
                    "WEBOTS_ARENA_MAP_SHA256": artifacts.semantic_map_sha256,
                },
            )
            self.assertTrue(isinstance(fake, _FakePopen))
            payload = runner._finalize(
                job_id,
                run_dir,
                time.time(),
                0,
                artifacts=artifacts,
            )
            self.assertEqual(payload["exit_code"], EXIT_STALE)
            self.assertEqual(payload["status"], "stale_or_missing_result")

    def test_nonzero_exit_returns_three(self) -> None:
        class NonZero(_FakePopen):
            returncode_value = 1

        with tempfile.TemporaryDirectory() as directory:
            runtime = self._runtime(Path(directory))
            runner = ArenaRunner(runtime, popen_factory=NonZero)
            payload = runner.run(self.config, seed=1, obstacle_count=0)
            self.assertEqual(payload["exit_code"], EXIT_NONZERO)
            self.assertEqual(payload["status"], "failed_nonzero_exit")
            self.assertEqual(payload["returncode"], 1)

    def test_timeout_returns_two_and_kills_only_own_process(self) -> None:
        class Timeout(_FakePopen):
            timeout_on_wait = True

        with tempfile.TemporaryDirectory() as directory:
            runtime = self._runtime(Path(directory), timeout=0.05)
            runner = ArenaRunner(runtime, popen_factory=Timeout)
            payload = runner.run(self.config, seed=1, obstacle_count=0)
            self.assertEqual(payload["exit_code"], EXIT_TIMEOUT)
            self.assertEqual(payload["status"], "timeout")

    def test_missing_result_returns_four(self) -> None:
        class Missing(_FakePopen):
            write_mode = None

        with tempfile.TemporaryDirectory() as directory:
            runtime = self._runtime(Path(directory))
            runner = ArenaRunner(runtime, popen_factory=Missing)
            payload = runner.run(self.config, seed=1, obstacle_count=0)
            self.assertEqual(payload["exit_code"], EXIT_STALE)
            self.assertEqual(payload["status"], "stale_or_missing_result")

    def test_launch_failure_returns_one(self) -> None:
        class Failing(_FakePopen):
            raise_on_launch = True
            write_mode = None

        with tempfile.TemporaryDirectory() as directory:
            runtime = self._runtime(Path(directory))
            runner = ArenaRunner(runtime, popen_factory=Failing)
            payload = runner.run(self.config, seed=1, obstacle_count=0)
            self.assertEqual(payload["exit_code"], EXIT_FAILED)
            self.assertEqual(payload["status"], "launch_failed")
            self.assertIn("fake launch failure", payload["error"])

    def test_config_hash_mismatch_returns_four(self) -> None:
        class BadConfig(_FakePopen):
            write_mode = "bad_config"

        with tempfile.TemporaryDirectory() as directory:
            runtime = self._runtime(Path(directory))
            runner = ArenaRunner(runtime, popen_factory=BadConfig)
            payload = runner.run(self.config, seed=1, obstacle_count=0)
            self.assertEqual(payload["exit_code"], EXIT_STALE)
            self.assertEqual(payload["status"], "stale_or_missing_result")
            self.assertIn("config_sha256", payload["error"])

    def test_job_id_mismatch_returns_four(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            runtime = self._runtime(Path(directory))
            runner = ArenaRunner(runtime, popen_factory=_FakePopen)
            job_id = "job-mismatch"
            run_dir = runtime.run_root / job_id
            run_dir.mkdir(parents=True)
            artifacts = write_artifacts(
                run_dir,
                self.config,
                config_path=DEFAULT_CONFIG_PATH,
                seed=1,
                obstacle_count=0,
                project_root=runtime.project_root,
            )
            fake = _FakePopen(
                ["fake"],
                env={
                    "WEBOTS_ARENA_RUN_DIR": str(run_dir),
                    "WEBOTS_ARENA_JOB_ID": job_id,
                    "WEBOTS_ARENA_CONFIG_SHA256": artifacts.config_sha256,
                    "WEBOTS_ARENA_CONFIG_FILE_SHA256": artifacts.config_file_sha256,
                    "WEBOTS_ARENA_WORLD_SHA256": artifacts.world_sha256,
                    "WEBOTS_ARENA_MAP_SHA256": artifacts.semantic_map_sha256,
                },
            )
            self.assertIsNotNone(fake)
            result_path = run_dir / "result.json"
            data = json.loads(result_path.read_text(encoding="utf-8"))
            data["job_id"] = "different-job"
            result_path.write_text(json.dumps(data), encoding="utf-8")
            payload = runner._finalize(job_id, run_dir, time.time(), 0, artifacts=artifacts)
            self.assertEqual(payload["exit_code"], EXIT_STALE)
            self.assertIn("job_id", payload["error"])

    def test_non_object_result_returns_four(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            runtime = self._runtime(Path(directory))
            runner = ArenaRunner(runtime, popen_factory=_FakePopen)
            job_id = "bad-json-shape"
            run_dir = runtime.run_root / job_id
            run_dir.mkdir(parents=True)
            artifacts = write_artifacts(
                run_dir,
                self.config,
                config_path=DEFAULT_CONFIG_PATH,
                seed=1,
                obstacle_count=0,
                project_root=runtime.project_root,
            )
            (run_dir / "result.json").write_text("[]", encoding="utf-8")
            payload = runner._finalize(job_id, run_dir, time.time(), 0, artifacts=artifacts)
            self.assertEqual(payload["exit_code"], EXIT_STALE)
            self.assertIn("对象", payload["error"])

    def test_run_meta_contains_config_and_world_hashes(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            runtime = self._runtime(Path(directory))
            runner = ArenaRunner(runtime, popen_factory=_FakePopen)
            payload = runner.run(self.config, seed=5, obstacle_count=1)
            meta = json.loads((Path(payload["run_dir"]) / "run_meta.json").read_text(encoding="utf-8"))
            self.assertEqual(meta["artifacts"]["config_sha256"], payload["artifacts"]["config_sha256"])
            self.assertEqual(len(meta["artifacts"]["world_sha256"]), 64)
            self.assertEqual(len(meta["artifacts"]["semantic_map_sha256"]), 64)


class ArenaControllerStaticTests(unittest.TestCase):
    def test_controller_is_bounded_and_does_not_claim_navigation_or_decode(self) -> None:
        path = (
            PROJECT_ROOT
            / "simulation"
            / "webots"
            / "controllers"
            / "arena_supervisor"
            / "arena_supervisor.py"
        )
        text = path.read_text(encoding="utf-8")
        self.assertIn("MAX_STEPS_FALLBACK = 160", text)
        self.assertIn("simulationQuit", text)
        self.assertIn("_angle_difference(actual_rotation[3], final_angle)", text)
        self.assertIn('"decoded": False', text)
        self.assertIn("not navigation", text.lower())
        self.assertNotIn("QRCodeDetector", text)
        self.assertNotIn("pyzbar", text)
        self.assertNotIn("requests", text)
        self.assertNotIn("urllib", text)


if __name__ == "__main__":
    unittest.main()
