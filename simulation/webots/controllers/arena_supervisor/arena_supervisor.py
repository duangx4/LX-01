"""Bounded arena Supervisor controller for Webots R2025a.

The controller only validates the arena scene:
  * reads the generated semantic map;
  * rotates the kinematic turntable for a bounded number of steps;
  * checks that the three materials follow and remain 120 degrees apart;
  * verifies node geometry and rotations;
  * saves one top and one oblique PNG;
  * writes result.json and exits with simulationQuit(0/1).

It does not navigate, localise, grasp, decode the QR placeholder, model a
D500/HWT101, or compute vehicle dynamics.  The turntable rotation is scenario
animation, not evidence of robot navigation.
"""

from __future__ import annotations

import hashlib
import json
import math
import os
import sys
import time
import traceback

from controller import Supervisor

RESULT_SCHEMA = "car_arena_result/v1"
MAX_STEPS_FALLBACK = 160
BASIC_STEP_MS_FALLBACK = 32
SCOPE_NOTES = [
    "Arena geometry and kinematic turntable validation only.",
    "No vehicle dynamics, mecanum contact, navigation, localisation, path planning or grasping.",
    "No Leishen D500 lidar model; no calibrated HWT101 model.",
    "QR placeholder is not decoded; no recognition success is claimed.",
    "Supervisor turntable/placement is scene animation, not navigation evidence.",
    "No walls were added; all ground markings are non-colliding thin visual layers.",
    "The unparsed SLDASM files were not used.",
]


def sha256_bytes(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()


def sha256_file(path: str) -> str:
    digest = hashlib.sha256()
    with open(path, "rb") as handle:
        for chunk in iter(lambda: handle.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def _project_root() -> str:
    configured = os.environ.get("WEBOTS_ARENA_PROJECT_ROOT", "").strip()
    if configured:
        return os.path.abspath(configured)
    # .../simulation/webots/controllers/arena_supervisor/arena_supervisor.py
    return os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", "..", ".."))


def _run_dir(project_root: str) -> str:
    configured = os.environ.get("WEBOTS_ARENA_RUN_DIR", "").strip()
    if configured:
        return os.path.abspath(configured)
    stamp = time.strftime("%Y%m%d-%H%M%S")
    return os.path.join(project_root, "logs", "webots-arena", f"manual-{stamp}-{os.getpid()}")


def _job_id(run_dir: str) -> str:
    configured = os.environ.get("WEBOTS_ARENA_JOB_ID", "").strip()
    if configured:
        return configured
    return os.path.basename(run_dir)


def _read_json(path: str) -> dict:
    with open(path, "r", encoding="utf-8") as handle:
        return json.load(handle)


def _q(value: float) -> float:
    return round(float(value), 9)


def _vec(values) -> list[float]:
    return [_q(value) for value in values]


def _norm_angle(value: float) -> float:
    return value % (2.0 * math.pi)


def _angle_difference(first: float, second: float) -> float:
    delta = (first - second + math.pi) % (2.0 * math.pi) - math.pi
    return abs(delta)


def _first_geometry(node, depth: int = 0):
    """Depth-first search for the first Box/Cylinder/Plane under a node."""
    if node is None or depth > 8:
        return None
    try:
        node_type = node.getTypeName()
    except Exception:
        return None
    if node_type in ("Box", "Cylinder", "Plane"):
        return node
    for field_name in ("children", "geometry"):
        try:
            node_field = node.getField(field_name)
        except Exception:
            node_field = None
        if node_field is None:
            continue
        try:
            count = node_field.getCount()
        except Exception:
            count = 0
        if count > 0:
            for index in range(count):
                try:
                    child = node_field.getMFNode(index)
                except Exception:
                    child = None
                found = _first_geometry(child, depth + 1)
                if found is not None:
                    return found
        else:
            try:
                child = node_field.getSFNode()
            except Exception:
                child = None
            found = _first_geometry(child, depth + 1)
            if found is not None:
                return found
    return None


def _node_geometry(node):
    geometry = _first_geometry(node)
    if geometry is None:
        return None
    node_type = geometry.getTypeName()
    if node_type == "Box":
        return {
            "type": "Box",
            "size_m": _vec(geometry.getField("size").getSFVec3f()),
        }
    if node_type == "Cylinder":
        return {
            "type": "Cylinder",
            "radius_m": _q(geometry.getField("radius").getSFFloat()),
            "height_m": _q(geometry.getField("height").getSFFloat()),
        }
    if node_type == "Plane":
        size = geometry.getField("size").getSFVec2f()
        return {"type": "Plane", "size_m": _vec(size)}
    return None


def _position(node):
    if node is None:
        return None
    try:
        return [float(value) for value in node.getPosition()]
    except Exception:
        return None


def _rotation(node):
    if node is None:
        return None
    try:
        return [float(value) for value in node.getField("rotation").getSFRotation()]
    except Exception:
        return None


def _close(first, second, tolerance: float = 1e-4) -> bool:
    if first is None or second is None:
        return False
    if isinstance(first, (list, tuple)) or isinstance(second, (list, tuple)):
        if not isinstance(first, (list, tuple)) or not isinstance(second, (list, tuple)):
            return False
        if len(first) != len(second):
            return False
        return all(_close(a, b, tolerance) for a, b in zip(first, second))
    try:
        return abs(float(first) - float(second)) <= tolerance
    except (TypeError, ValueError):
        return False


def _add_geometry_check(
    checks: list[dict],
    name: str,
    expected,
    actual,
    *,
    tolerance: float = 1e-4,
    note: str = "",
) -> bool:
    ok = _close(expected, actual, tolerance)
    checks.append(
        {
            "name": name,
            "expected": expected,
            "actual": actual,
            "tolerance": tolerance,
            "ok": ok,
            "note": note,
        }
    )
    return ok


def _node_by_def(supervisor, def_name: str, errors: list[str]):
    try:
        node = supervisor.getFromDef(def_name)
    except Exception as exc:  # noqa: BLE001
        errors.append(f"getFromDef({def_name}) exception: {exc!r}")
        return None
    if node is None:
        errors.append(f"missing DEF {def_name}")
    return node


def _image_stats(camera):
    if camera is None:
        return {"available": False}
    try:
        image = camera.getImageArray()
    except Exception as exc:  # noqa: BLE001
        return {"available": False, "error": repr(exc)}
    if not image:
        return {"available": False}
    total = 0
    pixels = 0
    minimum = 255
    maximum = 0
    distinct = set()
    try:
        width = len(image)
        height = len(image[0]) if width else 0
        step_x = max(1, width // 32)
        step_y = max(1, height // 32)
        for x in range(0, width, step_x):
            for y in range(0, height, step_y):
                pixel = image[x][y]
                for channel in pixel[:3]:
                    value = int(channel)
                    total += value
                    pixels += 1
                    minimum = min(minimum, value)
                    maximum = max(maximum, value)
                    if len(distinct) < 256:
                        distinct.add(value)
    except Exception as exc:  # noqa: BLE001
        return {"available": False, "error": repr(exc)}
    if pixels == 0:
        return {"available": False}
    return {
        "available": True,
        "pixel_samples": pixels,
        "mean": round(total / pixels, 3),
        "min": minimum,
        "max": maximum,
        "distinct_levels": len(distinct),
        "not_flat": maximum > minimum,
    }


def _save_camera(camera, path: str, name: str, result: dict) -> bool:
    if camera is None:
        result["errors"].append(f"{name} missing; cannot save image")
        return False
    try:
        ret = camera.saveImage(path, 100)
    except Exception as exc:  # noqa: BLE001
        result["errors"].append(f"{name} saveImage exception: {exc!r}")
        return False
    if ret != 0 or not os.path.isfile(path):
        result["errors"].append(
            f"{name} saveImage failed (return={ret}, exists={os.path.isfile(path)})"
        )
        return False
    with open(path, "rb") as handle:
        data = handle.read()
    result["images"][name] = {
        "path": os.path.abspath(path),
        "bytes": len(data),
        "sha256": sha256_bytes(data),
        "width": int(camera.getWidth()),
        "height": int(camera.getHeight()),
        "kind": "top" if name == "top" else "oblique",
        "note": (
            "Top view looking down -z with north approximately up."
            if name == "top"
            else "Oblique view from south-east above the arena."
        ),
    }
    return True


def _material_world_position(center, local, angle):
    c, s = math.cos(angle), math.sin(angle)
    return (
        center[0] + c * local[0] - s * local[1],
        center[1] + s * local[0] + c * local[1],
    )


def main() -> int:
    root = _project_root()
    run_dir = _run_dir(root)
    images_dir = os.path.join(run_dir, "images")
    os.makedirs(images_dir, exist_ok=True)
    job_id = _job_id(run_dir)

    map_path = os.environ.get("WEBOTS_ARENA_MAP_PATH", "").strip()
    if not map_path:
        map_path = os.path.join(root, "simulation", "webots", "arena", "semantic_map.json")
    map_path = os.path.abspath(map_path)

    result = {
        "schema": RESULT_SCHEMA,
        "status": "failed",
        "job_id": job_id,
        "run_dir": run_dir,
        "started_at_unix": round(time.time(), 3),
        "world": os.environ.get("WEBOTS_ARENA_WORLD", "simulation/webots/worlds/car_arena.wbt"),
        "webots_version": os.environ.get("WEBOTS_VERSION", ""),
        "config_sha256": os.environ.get("WEBOTS_ARENA_CONFIG_SHA256", ""),
        "config_file_sha256": os.environ.get("WEBOTS_ARENA_CONFIG_FILE_SHA256", ""),
        "world_sha256": os.environ.get("WEBOTS_ARENA_WORLD_SHA256", ""),
        "semantic_map_sha256": os.environ.get("WEBOTS_ARENA_MAP_SHA256", ""),
        "semantic_map_path": map_path,
        "placement_note": (
            "Supervisor only animates the turntable/placement for arena validation. "
            "This is not navigation, localisation, robot control or a competition run."
        ),
        "scope_notes": SCOPE_NOTES,
        "limits": {
            "basic_time_step_ms": BASIC_STEP_MS_FALLBACK,
            "max_steps": MAX_STEPS_FALLBACK,
            "budget_note": "Bounded loop: at most 160 steps at 32 ms (5.12 s simulation time).",
        },
        "turntable": {},
        "node_geometry": {"checks": [], "ok": False},
        "rotations": {},
        "images": {},
        "samples": [],
        "checks": {},
        "errors": [],
    }

    supervisor = None
    try:
        supervisor = Supervisor()
        timestep = int(supervisor.getBasicTimeStep())
        if timestep <= 0:
            timestep = BASIC_STEP_MS_FALLBACK
        result["limits"]["basic_time_step_ms"] = timestep

        try:
            map_data = _read_json(map_path)
            result["semantic_map_loaded"] = True
            if not result["semantic_map_sha256"]:
                result["semantic_map_sha256"] = sha256_file(map_path)
            if not result["config_sha256"]:
                result["config_sha256"] = str(map_data.get("config_sha256", ""))
            if not result["config_file_sha256"]:
                result["config_file_sha256"] = str(map_data.get("config_file_sha256", ""))
            if not result["world_sha256"]:
                result["world_sha256"] = str(map_data.get("world_sha256", ""))
        except Exception as exc:  # noqa: BLE001
            result["semantic_map_loaded"] = False
            result["errors"].append(f"semantic map read failed: {exc!r}")
            map_data = {}

        raw = map_data.get("raw_material", {}) if isinstance(map_data, dict) else {}
        field = map_data.get("field", {}) if isinstance(map_data, dict) else {}
        robot_info = map_data.get("robot", {}) if isinstance(map_data, dict) else {}
        period = float(raw.get("period_s", 8.0))
        if not math.isfinite(period) or period <= 0:
            period = 8.0
            result["errors"].append("invalid turntable period in semantic map; using 8 s")
        result["limits"]["turntable_period_s"] = period

        max_steps = MAX_STEPS_FALLBACK
        top_camera = supervisor.getDevice("arena_top_camera")
        oblique_camera = supervisor.getDevice("arena_oblique_camera")
        for camera in (top_camera, oblique_camera):
            if camera is None:
                result["errors"].append("missing camera device")
            else:
                camera.enable(timestep)

        turntable = _node_by_def(supervisor, "TURNTABLE", result["errors"])
        materials = [
            _node_by_def(supervisor, f"MATERIAL_{index}", result["errors"])
            for index in range(3)
        ]

        # Reset to a known initial rotation before the bounded loop.
        initial_angle = 0.0
        if turntable is not None:
            try:
                turntable.getField("rotation").setSFRotation([0.0, 0.0, 1.0, initial_angle])
            except Exception as exc:  # noqa: BLE001
                result["errors"].append(f"turntable initial rotation failed: {exc!r}")

        step_index = 0
        angle_set = initial_angle
        time_set = float(supervisor.getTime())
        while step_index < max_steps:
            current_time = float(supervisor.getTime())
            angle_set = 2.0 * math.pi * current_time / period
            time_set = current_time
            if turntable is not None:
                try:
                    turntable.getField("rotation").setSFRotation([0.0, 0.0, 1.0, angle_set])
                except Exception as exc:  # noqa: BLE001
                    result["errors"].append(f"turntable rotation update failed: {exc!r}")
                    break
            if supervisor.step(timestep) == -1:
                result["errors"].append(f"simulation stopped at step {step_index}")
                break
            step_index += 1
            if step_index % 20 == 0:
                positions = [_position(node) for node in materials]
                result["samples"].append(
                    {
                        "step": step_index,
                        "sim_time_s": round(float(supervisor.getTime()), 6),
                        "turntable_angle_rad": round(angle_set, 9),
                        "material_positions_m": [
                            _vec(position) if position is not None else None
                            for position in positions
                        ],
                    }
                )

        final_time = float(supervisor.getTime())
        final_angle = angle_set
        result["turntable"] = {
            "center_m": _vec(raw.get("center_m", [0.0, 0.0])),
            "disc_diameter_m": raw.get("disc_diameter_m"),
            "height_m": raw.get("height_m"),
            "period_s": period,
            "initial_angle_rad": initial_angle,
            "final_angle_rad": round(final_angle, 9),
            "angle_set_time_s": round(time_set, 6),
            "final_sim_time_s": round(final_time, 6),
            "angle_delta_rad": round(final_angle - initial_angle, 9),
            "mode": "continuous_rotation",
            "dwell_rule": raw.get("dwell_rule", "unknown"),
            "experimental_dwell_s": raw.get("experimental_dwell_s"),
            "dwell_applied": False,
            "dwell_note": "Dwell rule is unknown; this bounded run uses continuous rotation only.",
            "materials": [],
        }

        # Material follow and 120-degree checks.
        material_size = raw.get("material_size_m")
        if material_size is None:
            # Fall back to the semantic map local positions plus a conservative
            # check that only compares x/y; geometry checks still report size.
            material_size = 0.06
        center = [float(value) for value in raw.get("center_m", [0.0, 0.0])]
        ring_radius = raw.get("material_ring_radius_m")
        local_positions = [
            item.get("local_position_m") for item in raw.get("materials", [])
        ]
        follow_errors: list[float] = []
        material_entries: list[dict] = []
        for index, node in enumerate(materials):
            actual = _position(node)
            local = (
                local_positions[index]
                if index < len(local_positions) and local_positions[index] is not None
                else [0.0, 0.0]
            )
            expected_xy = _material_world_position(center, local, final_angle)
            expected_z = float(raw.get("height_m", 0.09)) + float(material_size) / 2.0
            if actual is None:
                error = float("inf")
            else:
                error = math.hypot(actual[0] - expected_xy[0], actual[1] - expected_xy[1])
                error = max(error, abs(actual[2] - expected_z))
            follow_errors.append(error)
            angle = (
                math.atan2(actual[1] - center[1], actual[0] - center[0])
                if actual is not None
                else float("nan")
            )
            material_entries.append(
                {
                    "index": index,
                    "actual_world_position_m": _vec(actual) if actual is not None else None,
                    "expected_world_position_m": _vec([expected_xy[0], expected_xy[1], expected_z]),
                    "follow_error_m": round(error, 9) if math.isfinite(error) else None,
                    "angle_rad": round(angle, 9) if math.isfinite(angle) else None,
                    "local_position_m": _vec(local),
                }
            )
        result["turntable"]["materials"] = material_entries
        result["turntable"]["follow_errors_m"] = [
            round(value, 9) if math.isfinite(value) else None for value in follow_errors
        ]
        angles = sorted(
            _norm_angle(item["angle_rad"]) for item in material_entries if item["angle_rad"] is not None
        )
        if len(angles) == 3:
            diffs = [
                _norm_angle(angles[(index + 1) % 3] - angles[index]) for index in range(3)
            ]
            result["turntable"]["angular_spacing_deg"] = [
                round(math.degrees(value), 6) for value in diffs
            ]
        else:
            result["turntable"]["angular_spacing_deg"] = []
        if ring_radius is not None and all(item["actual_world_position_m"] for item in material_entries):
            radii = [
                math.hypot(
                    item["actual_world_position_m"][0] - center[0],
                    item["actual_world_position_m"][1] - center[1],
                )
                for item in material_entries
            ]
            result["turntable"]["radii_m"] = [round(value, 9) for value in radii]
        else:
            result["turntable"]["radii_m"] = []

        # Node geometry checks against the semantic map.
        geometry_checks: list[dict] = []
        # Check loaded collision shapes independently of the render geometry.
        def check_collision(def_name, expected):
            node = _node_by_def(supervisor, def_name, result["errors"])
            bound = node.getField("boundingObject").getSFNode() if node else None
            actual = _node_geometry(bound) if bound else None
            for key, value in expected.items():
                _add_geometry_check(geometry_checks, f"{def_name}_collision_{key}", value, actual.get(key) if actual else None, tolerance=1e-6)

        check_collision("ARENA_FLOOR", {"size_m": [2.4, 2.4, 0.02]})
        check_collision("TURNTABLE", {"radius_m": float(raw.get("disc_diameter_m", 0.3)) / 2, "height_m": raw.get("height_m", 0.09)})
        for obstacle in map_data.get("obstacles", {}).get("items", []):
            check_collision(f"OBSTACLE_{obstacle['index']:02d}", {"radius_m": obstacle["diameter_m"] / 2, "height_m": obstacle["height_m"]})
        floor = _node_by_def(supervisor, "ARENA_FLOOR", result["errors"])
        floor_geometry = _node_geometry(floor) if floor is not None else None
        expected_field = field.get("size_m", [2.4, 2.4])
        _add_geometry_check(
            geometry_checks,
            "floor_size_m",
            [float(expected_field[0]), float(expected_field[1]), 0.02],
            floor_geometry.get("size_m") if floor_geometry else None,
            tolerance=1e-4,
            note="Floor Box size; the height is the visual thickness, not a rule dimension.",
        )

        def check_zone(def_name: str, zone: dict, size_key: str = "size_m") -> None:
            node = _node_by_def(supervisor, def_name, result["errors"])
            actual_position = _position(node)
            actual_geometry = _node_geometry(node) if node is not None else None
            expected_center = zone.get("center_m", [0.0, 0.0])
            _add_geometry_check(
                geometry_checks,
                f"{zone.get('id', def_name)}_center_xy_m",
                [float(expected_center[0]), float(expected_center[1])],
                [actual_position[0], actual_position[1]] if actual_position else None,
                tolerance=1e-5,
                note="Ground marker translation.",
            )
            expected_size = zone.get(size_key)
            if expected_size:
                _add_geometry_check(
                    geometry_checks,
                    f"{zone.get('id', def_name)}_size_xy_m",
                    [float(expected_size[0]), float(expected_size[1])],
                    actual_geometry.get("size_m", [None, None])[:2] if actual_geometry else None,
                    tolerance=1e-5,
                    note="Ground marker Box footprint.",
                )

        for zone in map_data.get("forbidden_blocks", []):
            def_name = "FORBIDDEN_" + str(zone.get("id", "")).split("_")[-1].upper()
            check_zone(def_name, zone)
        for index, zone in enumerate(map_data.get("start_stop_zones", [])):
            check_zone("START_TOP" if index == 0 else "START_BOTTOM", zone)
        station_defs = ["STAGING_ZONE", "ROUGHING_ZONE"]
        for index, zone in enumerate(map_data.get("stations", [])):
            if index < len(station_defs):
                check_zone(station_defs[index], zone)
                for placement_index, xy in enumerate(zone.get("placements_m", []), start=1):
                    def_name = f"{station_defs[index]}_PLACE_{placement_index}"
                    node = _node_by_def(supervisor, def_name, result["errors"])
                    actual = _position(node)
                    _add_geometry_check(geometry_checks, def_name + "_center_xy_m", xy, actual[:2] if actual else None, tolerance=1e-6)

        # Paint is a rule boundary, not a wall or step in the physics engine.
        marker_defs = ["FORBIDDEN_NE", "FORBIDDEN_NW", "FORBIDDEN_SW", "FORBIDDEN_SE", "START_TOP", "START_BOTTOM", "STAGING_ZONE", "ROUGHING_ZONE"]
        for def_name in marker_defs:
            node = _node_by_def(supervisor, def_name, result["errors"])
            bound = node.getField("boundingObject").getSFNode() if node else None
            _add_geometry_check(geometry_checks, def_name + "_has_collision", 0, int(bound is not None) if node else None, tolerance=0)

        if turntable is not None:
            actual_position = _position(turntable)
            actual_geometry = _node_geometry(turntable)
            expected_center = raw.get("center_m", [0.0, 0.0])
            _add_geometry_check(
                geometry_checks,
                "turntable_center_xy_m",
                [float(expected_center[0]), float(expected_center[1])],
                [actual_position[0], actual_position[1]] if actual_position else None,
                tolerance=1e-5,
                note="Turntable centre in world coordinates.",
            )
            _add_geometry_check(
                geometry_checks,
                "turntable_disc_diameter_m",
                raw.get("disc_diameter_m"),
                actual_geometry.get("radius_m", 0) * 2.0 if actual_geometry else None,
                tolerance=1e-5,
                note="Disc diameter from Cylinder radius.",
            )
            _add_geometry_check(
                geometry_checks,
                "turntable_height_m",
                raw.get("height_m"),
                actual_geometry.get("height_m") if actual_geometry else None,
                tolerance=1e-5,
                note="Cylinder height.",
            )

        for index, node in enumerate(materials):
            actual_geometry = _node_geometry(node) if node is not None else None
            expected_size = material_size
            _add_geometry_check(
                geometry_checks,
                f"material_{index}_size_m",
                [float(expected_size), float(expected_size), float(expected_size)],
                actual_geometry.get("size_m") if actual_geometry else None,
                tolerance=1e-5,
                note="Material Box size.",
            )

        obstacle_nodes = []
        for index, obstacle in enumerate(map_data.get("obstacles", {}).get("items", [])):
            def_name = f"OBSTACLE_{int(obstacle.get('index', index)):02d}"
            node = _node_by_def(supervisor, def_name, result["errors"])
            obstacle_nodes.append(node)
            actual_position = _position(node)
            actual_geometry = _node_geometry(node) if node is not None else None
            expected_center = obstacle.get("center_m", [0.0, 0.0])
            _add_geometry_check(
                geometry_checks,
                f"obstacle_{index}_center_xy_m",
                [float(expected_center[0]), float(expected_center[1])],
                [actual_position[0], actual_position[1]] if actual_position else None,
                tolerance=1e-5,
                note="Obstacle translation.",
            )
            _add_geometry_check(
                geometry_checks,
                f"obstacle_{index}_diameter_m",
                obstacle.get("diameter_m"),
                actual_geometry.get("radius_m", 0) * 2.0 if actual_geometry else None,
                tolerance=1e-5,
                note="Cylinder diameter.",
            )
            _add_geometry_check(
                geometry_checks,
                f"obstacle_{index}_height_m",
                obstacle.get("height_m"),
                actual_geometry.get("height_m") if actual_geometry else None,
                tolerance=1e-5,
                note="Cylinder height.",
            )

        qr = map_data.get("qr_board", {})
        qr_node = _node_by_def(supervisor, "QR_PLACEHOLDER", result["errors"])
        qr_position = _position(qr_node)
        qr_geometry = _node_geometry(qr_node) if qr_node is not None else None
        qr_expected_center = qr.get("center_m", [1.24, 0.0, 0.3])
        _add_geometry_check(
            geometry_checks,
            "qr_placeholder_center_m",
            [float(value) for value in qr_expected_center],
            qr_position,
            tolerance=1e-5,
            note="Visual placeholder only; no decode.",
        )
        _add_geometry_check(
            geometry_checks,
            "qr_placeholder_size_m",
            [float(value) for value in qr.get("size_m", [0.01, 0.28, 0.28])],
            qr_geometry.get("size_m") if qr_geometry else None,
            tolerance=1e-5,
            note="Panel Box size.",
        )
        result["qr"] = {
            "kind": qr.get("kind", "visual_placeholder"),
            "decoded": False,
            "decoder_implemented": False,
            "note": "Explicit visual placeholder; no QR decoding and no recognition claim.",
        }
        result["node_geometry"] = {
            "checks": geometry_checks,
            "ok": bool(geometry_checks) and all(item["ok"] for item in geometry_checks),
        }

        # Rotation checks.
        actual_rotation = _rotation(turntable) if turntable is not None else None
        rotation_ok = bool(actual_rotation) and _close(actual_rotation[:3], [0.0, 0.0, 1.0], 1e-5)
        # Webots normalises an axis-angle angle to [-pi, pi].  Compare the
        # expected continuous angle modulo 2*pi rather than raw values.
        angle_error = (
            _angle_difference(actual_rotation[3], final_angle)
            if actual_rotation is not None
            else float("inf")
        )
        angle_ok = bool(actual_rotation) and angle_error <= 1e-4
        follow_ok = bool(follow_errors) and all(
            math.isfinite(value) and value <= 2e-4 for value in follow_errors
        )
        spacing_ok = (
            len(result["turntable"].get("angular_spacing_deg", [])) == 3
            and all(
                abs(value - 120.0) <= 0.01
                for value in result["turntable"]["angular_spacing_deg"]
            )
        )
        radius_ok = False
        if ring_radius is not None and result["turntable"].get("radii_m"):
            radius_ok = all(
                abs(value - float(ring_radius)) <= 1e-4
                for value in result["turntable"]["radii_m"]
            )
        result["rotations"] = {
            "turntable_axis": _vec(actual_rotation[:3]) if actual_rotation else None,
            "turntable_angle_rad": _q(actual_rotation[3]) if actual_rotation else None,
            "expected_angle_rad": _q(final_angle),
            "angle_error_rad": round(angle_error, 12) if math.isfinite(angle_error) else None,
            "angle_normalisation": "Webots normalises axis-angle to [-pi, pi]; expected angle is compared modulo 2*pi.",
            "axis_z_ok": rotation_ok,
            "angle_ok": angle_ok,
            "materials_follow": follow_ok,
            "materials_120deg": spacing_ok,
            "material_radius_ok": radius_ok,
            "angle_changed": abs(final_angle - initial_angle) > 0.1,
            "ok": rotation_ok and angle_ok and follow_ok and spacing_ok and radius_ok,
        }

        # Images after the bounded motion.
        _save_camera(top_camera, os.path.join(images_dir, "top.png"), "top", result)
        _save_camera(
            oblique_camera, os.path.join(images_dir, "oblique.png"), "oblique", result
        )
        top_stats = _image_stats(top_camera)
        oblique_stats = _image_stats(oblique_camera)
        result["camera_stats"] = {"top": top_stats, "oblique": oblique_stats}

        checks = {
            "sim_time_advanced": final_time > 0.0,
            "finite_step_budget": step_index <= max_steps,
            "turntable_period_configured": 6.0 <= period <= 10.0,
            "turntable_angle_updated": abs(final_angle - initial_angle) > 0.1,
            "materials_present": all(node is not None for node in materials),
            "materials_follow_turntable": follow_ok,
            "materials_120deg": spacing_ok,
            "material_radius_ok": radius_ok,
            "images_saved": len(result["images"]) == 2
            and all(item.get("bytes", 0) > 0 for item in result["images"].values()),
            "top_camera_not_flat": bool(top_stats.get("not_flat")),
            "oblique_camera_not_flat": bool(oblique_stats.get("not_flat")),
            "node_geometry_ok": result["node_geometry"]["ok"],
            "rotations_ok": result["rotations"]["ok"],
            "field_size_ok": _close(
                [float(expected_field[0]), float(expected_field[1])],
                [2.4, 2.4],
                1e-4,
            )
            if len(expected_field) >= 2
            else False,
            "config_hash_present": len(result["config_sha256"]) == 64,
            "world_hash_present": len(result["world_sha256"]) == 64,
            "semantic_map_loaded": bool(result.get("semantic_map_loaded")),
            "no_qr_decode_claim": result["qr"]["decoded"] is False,
        }
        result["checks"] = checks
        result["status"] = "ok" if all(checks.values()) else "failed"
        if result["status"] != "ok":
            failed = [name for name, value in checks.items() if not value]
            result["errors"].append("failed checks: " + ", ".join(failed))

    except Exception as exc:  # noqa: BLE001
        result["status"] = "failed"
        result["errors"].append(f"{type(exc).__name__}: {exc}")
        result["traceback"] = traceback.format_exc()
    finally:
        result["finished_at_unix"] = round(time.time(), 3)
        try:
            with open(os.path.join(run_dir, "result.json"), "w", encoding="utf-8") as handle:
                json.dump(result, handle, ensure_ascii=False, indent=2, allow_nan=False)
        except Exception as exc:  # noqa: BLE001
            print(f"failed to write result.json: {exc!r}", file=sys.stderr)
        if supervisor is not None:
            try:
                supervisor.simulationQuit(0 if result["status"] == "ok" else 1)
            except Exception:  # noqa: BLE001
                pass
    return 0


if __name__ == "__main__":
    sys.exit(main())
