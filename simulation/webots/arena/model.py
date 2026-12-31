"""Configuration loading and finite-value validation for the 2027 arena.

The JSON file under ``config/`` is the parameterised standard library.  Every
geometric value has an explicit unit, source and status.  This module also
verifies that the rule PDF hash recorded in the configuration still matches the
local archived original.
"""

from __future__ import annotations

import hashlib
import json
import math
from .material import base_radius
import os
import re
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Mapping

PROJECT_ROOT = Path(__file__).resolve().parents[3]
CONFIG_RELATIVE = Path("simulation") / "webots" / "arena" / "config" / "arena_config.json"
DEFAULT_CONFIG_PATH = PROJECT_ROOT / CONFIG_RELATIVE
CONFIG_SCHEMA = "car_arena_config/v1"

STATUSES = {"rule", "derived_layout", "assumed", "unknown"}
START_ZONE_POLICIES = {"allow", "deny", "require_contained"}

TOP_LEVEL_KEYS = {
    "schema",
    "name",
    "metadata",
    "rule_source",
    "params",
    "scenario",
    "robot",
    "simulation",
    "colors",
}
PARAM_KEYS = {"value", "unit", "source", "status", "note"}


class ConfigError(ValueError):
    """The arena configuration is missing, malformed or out of range."""


@dataclass(frozen=True)
class ParamSpec:
    unit: str
    minimum: float
    maximum: float
    integer: bool = False
    allow_equal: bool = True


# The table is deliberately code-owned.  A configuration cannot widen its own
# limits by editing a paired JSON schema, and typos in parameter names fail
# closed instead of being silently ignored.
PARAM_SPECS: dict[str, ParamSpec] = {
    "field_size_m": ParamSpec("m", 1.0, 10.0),
    "corridor_width_m": ParamSpec("m", 0.05, 1.0),
    "forbidden_block_size_m": ParamSpec("m", 0.05, 1.0),
    "start_zone_size_m": ParamSpec("m", 0.05, 1.0),
    "raw_material_disc_diameter_m": ParamSpec("m", 0.1, 1.0),
    "raw_material_height_m": ParamSpec("m", 0.08, 0.10),
    "turntable_period_s": ParamSpec("s", 6.0, 10.0),
    "station_long_m": ParamSpec("m", 0.1, 2.0),
    "station_short_m": ParamSpec("m", 0.05, 1.0),
    "obstacle_diameter_m": ParamSpec("m", 0.01, 0.2),
    "obstacle_height_m": ParamSpec("m", 0.01, 0.5),
    "material_size_m": ParamSpec("m", 0.01, 0.08),
    "material_ring_radius_m": ParamSpec("m", 0.02, 0.15),
    "material_initial_phase_deg": ParamSpec("deg", -360.0, 360.0),
    "forbidden_block_center_abs_m": ParamSpec("m", 0.0, 5.0),
    "start_zone_center_x_m": ParamSpec("m", -5.0, 5.0),
    "start_zone_center_abs_y_m": ParamSpec("m", 0.0, 5.0),
    "staging_center_x_m": ParamSpec("m", -5.0, 5.0),
    "staging_center_y_m": ParamSpec("m", -5.0, 5.0),
    "roughing_center_x_m": ParamSpec("m", -5.0, 5.0),
    "roughing_center_y_m": ParamSpec("m", -5.0, 5.0),
    "placement_spacing_m": ParamSpec("m", 0.01, 0.5),
    "placement_marker_radius_m": ParamSpec("m", 0.005, 0.1),
    "station_surface_height_m": ParamSpec("m", 0.0, 0.2),
    "raw_material_center_x_m": ParamSpec("m", -2.0, 2.0),
    "raw_material_center_y_m": ParamSpec("m", 0.0, 5.0),
    "qr_board_center_x_m": ParamSpec("m", -5.0, 5.0),
    "qr_board_center_y_m": ParamSpec("m", -5.0, 5.0),
    "qr_board_center_z_m": ParamSpec("m", 0.0, 2.0),
    "qr_board_width_m": ParamSpec("m", 0.01, 2.0),
    "qr_board_height_m": ParamSpec("m", 0.01, 2.0),
    "qr_board_thickness_m": ParamSpec("m", 0.001, 0.2),
    "obstacle_min_clearance_m": ParamSpec("m", 0.0, 0.2),
    "marking_lift_m": ParamSpec("m", 0.0, 0.002),
    "marking_thickness_m": ParamSpec("m", 0.00001, 0.002),
    "robot_length_m": ParamSpec("m", 0.01, 1.0),
    "robot_width_m": ParamSpec("m", 0.01, 1.0),
    "robot_height_m": ParamSpec("m", 0.01, 2.0),
    "basic_time_step_ms": ParamSpec("ms", 1, 100, integer=True),
    "loop_steps": ParamSpec("steps", 10, 1000, integer=True),
    "camera_top_height_m": ParamSpec("m", 0.2, 10.0),
    "camera_oblique_x_m": ParamSpec("m", -10.0, 10.0),
    "camera_oblique_y_m": ParamSpec("m", -10.0, 10.0),
    "camera_oblique_z_m": ParamSpec("m", 0.2, 10.0),
    "camera_resolution_px": ParamSpec("px", 64, 2048, integer=True),
    "camera_fov_rad": ParamSpec("rad", 0.1, 3.0),
    "camera_near_m": ParamSpec("m", 0.001, 1.0),
    "camera_far_m": ParamSpec("m", 0.1, 20.0),
    "experimental_dwell_s": ParamSpec("s", 0.0, 10.0),
}

DEFAULT_SIMULATION = {
    "controller": "arena_supervisor",
    "world": "car_arena.wbt",
    "run_root": "logs/webots-arena",
    "timeout_s": 180.0,
}

_HEX64 = re.compile(r"^[0-9a-f]{64}$")


def _reject_constant(value: str) -> None:
    raise ConfigError(f"JSON 中出现非有限常量: {value}")


def _finite_number(value: Any, label: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ConfigError(f"{label} 必须是数字，实际为 {type(value).__name__}")
    number = float(value)
    if not math.isfinite(number):
        raise ConfigError(f"{label} 必须是有限数，实际为 {value!r}")
    return number


def _nonempty_string(value: Any, label: str) -> str:
    if not isinstance(value, str) or not value.strip():
        raise ConfigError(f"{label} 必须是非空字符串")
    return value


def _require_keys(mapping: Mapping[str, Any], expected: set[str], label: str) -> None:
    missing = sorted(expected - set(mapping))
    extra = sorted(set(mapping) - expected)
    if missing:
        raise ConfigError(f"{label} 缺少字段: {', '.join(missing)}")
    if extra:
        raise ConfigError(f"{label} 含未知字段: {', '.join(extra)}")


def _parse_status(entry: Mapping[str, Any], label: str) -> None:
    status = entry.get("status")
    if status not in STATUSES:
        raise ConfigError(f"{label}.status 必须是 {sorted(STATUSES)} 之一，实际为 {status!r}")


def _validate_param(name: str, entry: Any) -> dict[str, Any]:
    if not isinstance(entry, dict):
        raise ConfigError(f"params.{name} 必须是对象")
    missing = sorted((PARAM_KEYS - {"note"}) - set(entry))
    if missing:
        raise ConfigError(f"params.{name} 缺少字段: {', '.join(missing)}")
    extra = sorted(set(entry) - PARAM_KEYS)
    if extra:
        raise ConfigError(f"params.{name} 含未知字段: {', '.join(extra)}")
    if "note" in entry:
        _nonempty_string(entry["note"], f"params.{name}.note")

    spec = PARAM_SPECS[name]
    unit = _nonempty_string(entry["unit"], f"params.{name}.unit")
    if unit != spec.unit:
        raise ConfigError(f"params.{name}.unit 必须是 {spec.unit!r}，实际为 {unit!r}")
    _nonempty_string(entry["source"], f"params.{name}.source")
    _parse_status(entry, f"params.{name}")

    value = entry["value"]
    if spec.integer:
        if isinstance(value, bool) or not isinstance(value, int):
            raise ConfigError(f"params.{name}.value 必须是整数")
    number = _finite_number(value, f"params.{name}.value")
    if number < spec.minimum or number > spec.maximum:
        raise ConfigError(
            f"params.{name}.value={number!r} 超出允许范围 "
            f"[{spec.minimum}, {spec.maximum}] {spec.unit}"
        )
    return dict(entry)


def _validate_rule_source(data: Mapping[str, Any], project_root: Path, verify: bool) -> None:
    required = {"title", "path", "pages", "sha256", "size_bytes"}
    _require_keys(data, required, "rule_source")
    _nonempty_string(data["title"], "rule_source.title")
    _nonempty_string(data["pages"], "rule_source.pages")
    relative = _nonempty_string(data["path"], "rule_source.path")
    digest = _nonempty_string(data["sha256"], "rule_source.sha256").lower()
    if not _HEX64.match(digest):
        raise ConfigError("rule_source.sha256 必须是 64 位小写十六进制 SHA-256")
    size = data["size_bytes"]
    if isinstance(size, bool) or not isinstance(size, int) or size <= 0:
        raise ConfigError("rule_source.size_bytes 必须是正整数")
    if Path(relative).is_absolute():
        raise ConfigError("rule_source.path 必须是项目内相对路径")
    if not verify:
        return
    root = project_root.resolve()
    target = (root / relative).resolve()
    try:
        target.relative_to(root)
    except ValueError as exc:
        raise ConfigError("rule_source.path 解析后越出项目目录") from exc
    if not target.is_file():
        raise ConfigError(f"规则原件不存在: {target}")
    actual_size = target.stat().st_size
    if actual_size != size:
        raise ConfigError(
            f"规则原件大小不匹配: 配置 {size}，实际 {actual_size}"
        )
    actual_digest = sha256_file(target)
    if actual_digest != digest:
        raise ConfigError(
            f"规则原件 SHA-256 不匹配: 配置 {digest}，实际 {actual_digest}"
        )


def _validate_colors(colors: Any) -> None:
    if not isinstance(colors, dict) or set(colors) != {str(i) for i in range(1, 7)}:
        raise ConfigError("colors 必须恰好包含编号 1-6")
    for key, entry in colors.items():
        if not isinstance(entry, dict):
            raise ConfigError(f"colors.{key} 必须是对象")
        _require_keys(entry, {"name", "rgb", "source", "status"}, f"colors.{key}")
        _nonempty_string(entry["name"], f"colors.{key}.name")
        _nonempty_string(entry["source"], f"colors.{key}.source")
        _parse_status(entry, f"colors.{key}")
        rgb = entry["rgb"]
        if not isinstance(rgb, list) or len(rgb) != 3:
            raise ConfigError(f"colors.{key}.rgb 必须是 3 个分量")
        for index, component in enumerate(rgb):
            number = _finite_number(component, f"colors.{key}.rgb[{index}]")
            if number < 0.0 or number > 1.0:
                raise ConfigError(f"colors.{key}.rgb[{index}] 必须在 [0,1]")


def _validate_scenario(scenario: Any) -> None:
    if not isinstance(scenario, dict):
        raise ConfigError("scenario 必须是对象")
    _require_keys(scenario, {"seed", "obstacle_count", "source", "status", "note"}, "scenario")
    for key in ("seed", "obstacle_count"):
        value = scenario[key]
        if isinstance(value, bool) or not isinstance(value, int):
            raise ConfigError(f"scenario.{key} 必须是整数")
    if scenario["seed"] < 0 or scenario["seed"] > 2**32 - 1:
        raise ConfigError("scenario.seed 必须在 [0, 2^32-1]")
    if scenario["obstacle_count"] < 0 or scenario["obstacle_count"] > 64:
        raise ConfigError("scenario.obstacle_count 必须在 [0, 64]")
    _nonempty_string(scenario["source"], "scenario.source")
    _nonempty_string(scenario["note"], "scenario.note")
    _parse_status(scenario, "scenario")


def _validate_robot(robot: Any) -> None:
    if not isinstance(robot, dict):
        raise ConfigError("robot 必须是对象")
    _require_keys(robot, {"start_zone_policy", "note"}, "robot")
    policy = robot["start_zone_policy"]
    if policy not in START_ZONE_POLICIES:
        raise ConfigError(
            f"robot.start_zone_policy 必须是 {sorted(START_ZONE_POLICIES)} 之一"
        )
    _nonempty_string(robot["note"], "robot.note")


def _validate_simulation(simulation: Any) -> None:
    if not isinstance(simulation, dict):
        raise ConfigError("simulation 必须是对象")
    _require_keys(
        simulation,
        {"controller", "world", "run_root", "timeout_s", "notes"},
        "simulation",
    )
    if simulation["controller"] != "arena_supervisor":
        raise ConfigError("simulation.controller 必须是 arena_supervisor")
    if simulation["world"] != "car_arena.wbt":
        raise ConfigError("simulation.world 必须是 car_arena.wbt")
    if simulation["run_root"] != "logs/webots-arena":
        raise ConfigError("simulation.run_root 必须是 logs/webots-arena")
    timeout = _finite_number(simulation["timeout_s"], "simulation.timeout_s")
    if timeout <= 0 or timeout > 3600:
        raise ConfigError("simulation.timeout_s 必须在 (0, 3600]")
    notes = simulation["notes"]
    if not isinstance(notes, list) or not notes or not all(isinstance(n, str) and n for n in notes):
        raise ConfigError("simulation.notes 必须是非空字符串数组")


def _cross_check(layout: Mapping[str, float]) -> None:
    """Reject geometrically impossible or mislabelled zone coordinates."""
    field = layout["field_size_m"]
    half = field / 2.0
    corridor = layout["corridor_width_m"]
    block = layout["forbidden_block_size_m"]
    start = layout["start_zone_size_m"]
    short = layout["station_short_m"]
    long = layout["station_long_m"]

    expected_block_center = corridor / 2.0 + block / 2.0
    if not math.isclose(
        layout["forbidden_block_center_abs_m"], expected_block_center, abs_tol=1e-9
    ):
        raise ConfigError(
            "forbidden_block_center_abs_m 必须等于 corridor_width_m/2 + "
            "forbidden_block_size_m/2"
        )
    if expected_block_center + block / 2.0 > half + 1e-9:
        raise ConfigError("禁行块超出场地边界")
    expected_start = half - start / 2.0
    if not math.isclose(layout["start_zone_center_x_m"], expected_start, abs_tol=1e-9):
        raise ConfigError("start_zone_center_x_m 必须等于 场地半宽 - 启停区半宽")
    if not math.isclose(
        layout["start_zone_center_abs_y_m"], expected_start, abs_tol=1e-9
    ):
        raise ConfigError("start_zone_center_abs_y_m 必须等于 场地半宽 - 启停区半宽")
    if not math.isclose(layout["staging_center_x_m"], -half + short / 2.0, abs_tol=1e-9):
        raise ConfigError("staging_center_x_m 必须等于 -场地半宽 + 站区短边/2")
    if not math.isclose(layout["staging_center_y_m"], 0.0, abs_tol=1e-9):
        raise ConfigError("staging_center_y_m 必须为 0")
    if not math.isclose(layout["roughing_center_x_m"], 0.0, abs_tol=1e-9):
        raise ConfigError("roughing_center_x_m 必须为 0")
    if not math.isclose(layout["roughing_center_y_m"], -half + short / 2.0, abs_tol=1e-9):
        raise ConfigError("roughing_center_y_m 必须等于 -场地半宽 + 站区短边/2")

    if long <= short:
        raise ConfigError("station_long_m 必须大于 station_short_m")
    if long > field + 1e-9:
        raise ConfigError("站区长边不能超过场地边长")
    if layout["placement_spacing_m"] + layout["placement_marker_radius_m"] > long / 2.0:
        raise ConfigError("三个放置中心或标记半径超出站区长边")
    if layout["raw_material_height_m"] < 0.08 or layout["raw_material_height_m"] > 0.10:
        raise ConfigError("raw_material_height_m 必须在 0.08-0.10 m")
    if layout["turntable_period_s"] < 6.0 or layout["turntable_period_s"] > 10.0:
        raise ConfigError("turntable_period_s 必须在 6-10 s")
    offset = layout["raw_material_center_y_m"] - half
    disc_radius = layout["raw_material_disc_diameter_m"] / 2.0
    intrusion = disc_radius - offset
    if intrusion < 0.075 - 1e-9 or intrusion > 0.085 + 1e-9:
        raise ConfigError(
            "raw_material_center_y_m 必须使转盘南缘伸入场地 75-85 mm（图1）"
        )
    if abs(layout["raw_material_center_x_m"]) > 0.1 + 1e-9:
        raise ConfigError("转盘中心距东缘必须在 1100-1300 mm（图1）")
    if offset >= disc_radius:
        raise ConfigError("转盘必须与场地北缘有交叠")
    if (
        layout["material_ring_radius_m"] + base_radius(layout["material_size_m"])
        > disc_radius + 1e-9
    ):
        raise ConfigError("物料超出转盘顶面")
    if layout["material_size_m"] > 0.08 + 1e-9:
        raise ConfigError("material_size_m 超过规则上限 80 mm")
    if layout["qr_board_center_x_m"] - layout["qr_board_thickness_m"] / 2.0 < half - 1e-9:
        raise ConfigError("二维码占位板必须位于东侧场外，避免被误当作场内结构")
    if layout["camera_oblique_x_m"] == 0 and layout["camera_oblique_y_m"] == 0:
        raise ConfigError("斜视相机不能位于场地中心正上方")


def validate_config(
    data: Any,
    *,
    project_root: str | os.PathLike[str] | None = None,
    verify_rule_hash: bool = True,
) -> dict[str, Any]:
    """Validate a decoded JSON object and return a normalised copy."""
    if not isinstance(data, dict):
        raise ConfigError("顶层必须是 JSON 对象")
    _require_keys(data, TOP_LEVEL_KEYS, "顶层")
    if data["schema"] != CONFIG_SCHEMA:
        raise ConfigError(f"schema 必须是 {CONFIG_SCHEMA}")
    _nonempty_string(data["name"], "name")

    metadata = data["metadata"]
    if not isinstance(metadata, dict):
        raise ConfigError("metadata 必须是对象")
    for key in ("created", "description", "coordinate_system", "layout_source", "disclaimer"):
        _nonempty_string(metadata.get(key), f"metadata.{key}")
    notes = metadata.get("layout_notes")
    if not isinstance(notes, list) or not notes or not all(isinstance(n, str) and n for n in notes):
        raise ConfigError("metadata.layout_notes 必须是非空字符串数组")

    root = Path(project_root).resolve() if project_root is not None else PROJECT_ROOT
    _validate_rule_source(data["rule_source"], root, verify_rule_hash)

    params = data["params"]
    if not isinstance(params, dict):
        raise ConfigError("params 必须是对象")
    missing = sorted(set(PARAM_SPECS) - set(params))
    extra = sorted(set(params) - set(PARAM_SPECS))
    if missing:
        raise ConfigError(f"params 缺少字段: {', '.join(missing)}")
    if extra:
        raise ConfigError(f"params 含未知字段: {', '.join(extra)}")
    normalised_params = {name: _validate_param(name, params[name]) for name in PARAM_SPECS}

    _validate_scenario(data["scenario"])
    _validate_robot(data["robot"])
    _validate_simulation(data["simulation"])
    _validate_colors(data["colors"])

    layout = {name: float(entry["value"]) for name, entry in normalised_params.items()}
    _cross_check(layout)

    normalised = {
        "schema": data["schema"],
        "name": data["name"],
        "metadata": dict(metadata),
        "rule_source": dict(data["rule_source"]),
        "params": normalised_params,
        "scenario": dict(data["scenario"]),
        "robot": dict(data["robot"]),
        "simulation": dict(data["simulation"]),
        "colors": {key: dict(value) for key, value in data["colors"].items()},
    }
    return normalised


def load_config(
    path: str | os.PathLike[str] | None = None,
    *,
    project_root: str | os.PathLike[str] | None = None,
    verify_rule_hash: bool = True,
) -> dict[str, Any]:
    """Read, parse and validate a configuration file."""
    target = Path(path) if path is not None else DEFAULT_CONFIG_PATH
    try:
        text = target.read_text(encoding="utf-8-sig")
    except OSError as exc:
        raise ConfigError(f"无法读取配置 {target}: {exc}") from exc
    try:
        data = json.loads(text, parse_constant=_reject_constant)
    except ConfigError:
        raise
    except json.JSONDecodeError as exc:
        raise ConfigError(f"配置 JSON 无效: {exc}") from exc
    return validate_config(
        data, project_root=project_root, verify_rule_hash=verify_rule_hash
    )


def param(config: Mapping[str, Any], name: str) -> float:
    """Return a validated numeric parameter value."""
    try:
        return float(config["params"][name]["value"])
    except (KeyError, TypeError, ValueError) as exc:
        raise ConfigError(f"缺少合法参数: {name}") from exc


def canonical_json_bytes(data: Any) -> bytes:
    """Deterministic UTF-8 JSON used for reproducible hashes."""
    try:
        text = json.dumps(
            data,
            ensure_ascii=False,
            sort_keys=True,
            separators=(",", ":"),
            allow_nan=False,
        )
    except (TypeError, ValueError) as exc:
        raise ConfigError(f"无法规范化 JSON: {exc}") from exc
    return text.encode("utf-8")


def sha256_bytes(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()


def sha256_file(path: str | os.PathLike[str]) -> str:
    digest = hashlib.sha256()
    with open(path, "rb") as handle:
        for chunk in iter(lambda: handle.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def config_file_sha256(path: str | os.PathLike[str] | None = None) -> str:
    target = Path(path) if path is not None else DEFAULT_CONFIG_PATH
    return sha256_file(target)
