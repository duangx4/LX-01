"""Arena geometry, deterministic obstacle sampling and envelope checks.

All planar coordinates use the ENU frame documented in the configuration:
origin at arena centre, +x east, +y north, +z up, metres.  Angles are radians
counter-clockwise from +x unless a name ends in ``_deg``.

The passable grey region is the whole 2.4 m square minus the four pale-yellow
forbidden blocks.  It therefore includes both the central cross and the outer
perimeter; it is not only the central cross.
"""

from __future__ import annotations

import math
import random
from dataclasses import dataclass, field
from typing import Any, Iterable, Mapping, Sequence

Point = tuple[float, float]
Polygon = list[Point]

EPS = 1e-9
DEFAULT_START_POLICY = "allow"
START_POLICIES = {"allow", "deny", "require_contained"}


class LayoutError(ValueError):
    """The requested layout or pose cannot be represented legally."""


@dataclass(frozen=True)
class Rect:
    """Axis-aligned rectangle in the arena plane."""

    id: str
    label: str
    kind: str
    center: Point
    size: Point
    source: str
    status: str

    @property
    def half(self) -> Point:
        return (self.size[0] / 2.0, self.size[1] / 2.0)

    @property
    def bounds(self) -> tuple[float, float, float, float]:
        hx, hy = self.half
        return (
            self.center[0] - hx,
            self.center[1] - hy,
            self.center[0] + hx,
            self.center[1] + hy,
        )

    @property
    def polygon(self) -> Polygon:
        xmin, ymin, xmax, ymax = self.bounds
        return [(xmin, ymin), (xmax, ymin), (xmax, ymax), (xmin, ymax)]

    def contains_point(self, x: float, y: float, eps: float = EPS) -> bool:
        xmin, ymin, xmax, ymax = self.bounds
        return xmin - eps <= x <= xmax + eps and ymin - eps <= y <= ymax + eps

    def to_dict(self) -> dict[str, Any]:
        return {
            "id": self.id,
            "label": self.label,
            "kind": self.kind,
            "center_m": [round(self.center[0], 9), round(self.center[1], 9)],
            "size_m": [round(self.size[0], 9), round(self.size[1], 9)],
            "bounds_m": [round(value, 9) for value in self.bounds],
            "polygon_m": [[round(x, 9), round(y, 9)] for x, y in self.polygon],
            "rotation_rad": 0.0,
            "source": self.source,
            "status": self.status,
        }


@dataclass(frozen=True)
class Material:
    index: int
    color_code: int
    color_name: str
    rgb: tuple[float, float, float]
    ring_angle_rad: float
    local_position: Point
    initial_world_position: Point

    def to_dict(self) -> dict[str, Any]:
        return {
            "index": self.index,
            "color_code": self.color_code,
            "color_name": self.color_name,
            "rgb": [round(value, 6) for value in self.rgb],
            "ring_angle_rad": round(self.ring_angle_rad, 9),
            "local_position_m": [
                round(self.local_position[0], 9),
                round(self.local_position[1], 9),
            ],
            "initial_world_position_m": [
                round(self.initial_world_position[0], 9),
                round(self.initial_world_position[1], 9),
            ],
        }


@dataclass(frozen=True)
class Obstacle:
    index: int
    x: float
    y: float
    radius_m: float
    height_m: float
    seed: int

    @property
    def center(self) -> Point:
        return (self.x, self.y)

    def to_dict(self) -> dict[str, Any]:
        return {
            "id": f"obstacle_{self.index:02d}",
            "index": self.index,
            "center_m": [round(self.x, 9), round(self.y, 9)],
            "diameter_m": round(self.radius_m * 2.0, 9),
            "height_m": round(self.height_m, 9),
            "shape": "vertical_cylinder",
            "source": "rule says random draw, quantity/positions not frozen; this is a deterministic sample",
            "status": "assumed",
            "seed": self.seed,
        }


def _fmt(value: float) -> str:
    return f"{value:.9f}".rstrip("0").rstrip(".") or "0"


def _rect_polygon(center: Point, size: Point) -> Polygon:
    hx, hy = size[0] / 2.0, size[1] / 2.0
    return [
        (center[0] - hx, center[1] - hy),
        (center[0] + hx, center[1] - hy),
        (center[0] + hx, center[1] + hy),
        (center[0] - hx, center[1] + hy),
    ]


def rotated_rectangle(center: Point, length: float, width: float, yaw_rad: float) -> Polygon:
    """Return the four corners of a rotated rectangle.

    ``length`` is along the local +x axis and ``width`` along local +y before
    rotating by ``yaw_rad`` counter-clockwise about +z.
    """
    if not all(math.isfinite(value) for value in (*center, length, width, yaw_rad)):
        raise LayoutError("rotated_rectangle 的输入必须是有限数")
    if length <= 0 or width <= 0:
        raise LayoutError("length/width 必须为正数")
    c, s = math.cos(yaw_rad), math.sin(yaw_rad)
    hx, hy = length / 2.0, width / 2.0
    local = [(-hx, -hy), (hx, -hy), (hx, hy), (-hx, hy)]
    return [
        (center[0] + c * x - s * y, center[1] + s * x + c * y) for x, y in local
    ]


def _edge_axes(polygon: Sequence[Point]) -> list[Point]:
    axes: list[Point] = []
    for index, (x0, y0) in enumerate(polygon):
        x1, y1 = polygon[(index + 1) % len(polygon)]
        edge = (x1 - x0, y1 - y0)
        length = math.hypot(*edge)
        if length <= EPS:
            continue
        axes.append((-edge[1] / length, edge[0] / length))
    return axes


def _projections(polygon: Sequence[Point], axis: Point) -> tuple[float, float]:
    values = [x * axis[0] + y * axis[1] for x, y in polygon]
    return min(values), max(values)


def polygons_intersect(first: Sequence[Point], second: Sequence[Point]) -> bool:
    """Separating-axis test for two convex polygons; touching counts as overlap."""
    if len(first) < 3 or len(second) < 3:
        raise LayoutError("多边形至少需要 3 个顶点")
    for axis in _edge_axes(first) + _edge_axes(second):
        min_a, max_a = _projections(first, axis)
        min_b, max_b = _projections(second, axis)
        if max_a < min_b - EPS or max_b < min_a - EPS:
            return False
    return True


def point_in_polygon(x: float, y: float, polygon: Sequence[Point]) -> bool:
    """Inclusive point-in-convex-polygon test."""
    for index, (x0, y0) in enumerate(polygon):
        x1, y1 = polygon[(index + 1) % len(polygon)]
        cross = (x1 - x0) * (y - y0) - (y1 - y0) * (x - x0)
        if cross < -EPS:
            return False
    return True


def circle_intersects_rect(x: float, y: float, radius: float, rect: Rect) -> bool:
    xmin, ymin, xmax, ymax = rect.bounds
    closest_x = min(max(x, xmin), xmax)
    closest_y = min(max(y, ymin), ymax)
    dx = x - closest_x
    dy = y - closest_y
    return dx * dx + dy * dy <= radius * radius + EPS


def point_in_rect(x: float, y: float, rect: Rect, eps: float = EPS) -> bool:
    return rect.contains_point(x, y, eps)


@dataclass
class Layout:
    field_size: float
    corridor_width: float
    forbidden_blocks: tuple[Rect, ...]
    start_stop_zones: tuple[Rect, ...]
    staging: Rect
    roughing: Rect
    staging_placements: tuple[Point, ...]
    roughing_placements: tuple[Point, ...]
    raw_material_center: Point
    raw_material_disc_radius: float
    raw_material_height: float
    raw_material_period_s: float
    raw_material_ring_radius: float
    raw_material_initial_phase_rad: float
    raw_material_materials: tuple[Material, ...]
    qr_board_center: tuple[float, float, float]
    qr_board_size: tuple[float, float, float]
    robot_length: float
    robot_width: float
    robot_height: float
    start_zone_policy: str
    seed: int
    obstacle_count: int
    obstacle_radius: float
    obstacle_height: float
    obstacle_min_clearance: float
    colors: Mapping[str, Mapping[str, Any]]
    params: Mapping[str, Any]
    passable_gray_cells: tuple[Rect, ...] = field(default_factory=tuple)
    obstacles: tuple[Obstacle, ...] = field(default_factory=tuple)

    # ---- derived convenience properties ---------------------------------

    @property
    def half(self) -> float:
        return self.field_size / 2.0

    @property
    def field_bounds(self) -> tuple[float, float, float, float]:
        return (-self.half, -self.half, self.half, self.half)

    @property
    def station_zones(self) -> tuple[Rect, ...]:
        return (self.staging, self.roughing)

    @property
    def all_zones(self) -> tuple[Rect, ...]:
        return self.forbidden_blocks + self.start_stop_zones + self.station_zones

    def inside_field(self, x: float, y: float, eps: float = EPS) -> bool:
        if not (math.isfinite(x) and math.isfinite(y)):
            return False
        return -self.half - eps <= x <= self.half + eps and -self.half - eps <= y <= self.half + eps

    def classify_point(self, x: float, y: float) -> str:
        if not self.inside_field(x, y):
            return "outside_field"
        for zone in self.forbidden_blocks:
            if zone.contains_point(x, y):
                return "forbidden"
        for zone in self.station_zones:
            if zone.contains_point(x, y):
                return "station"
        for zone in self.start_stop_zones:
            if zone.contains_point(x, y):
                return "start_stop"
        return "passable_gray"

    def is_passable_gray(self, x: float, y: float) -> bool:
        return self.classify_point(x, y) == "passable_gray"

    # ---- obstacle sampling ----------------------------------------------

    def sample_obstacles(
        self,
        seed: int | None = None,
        count: int | None = None,
        min_clearance: float | None = None,
    ) -> tuple[Obstacle, ...]:
        if seed is not None and (isinstance(seed, bool) or not isinstance(seed, int)):
            raise LayoutError("seed 必须是整数")
        if count is not None and (isinstance(count, bool) or not isinstance(count, int)):
            raise LayoutError("obstacle_count 必须是整数")
        if min_clearance is not None and (
            isinstance(min_clearance, bool) or not isinstance(min_clearance, (int, float))
        ):
            raise LayoutError("min_clearance 必须是数字")
        actual_seed = self.seed if seed is None else int(seed)
        actual_count = self.obstacle_count if count is None else int(count)
        clearance = (
            self.obstacle_min_clearance if min_clearance is None else float(min_clearance)
        )
        if actual_seed < 0 or actual_seed > 2**32 - 1:
            raise LayoutError("seed 必须在 [0, 2^32-1]")
        if actual_count < 0 or actual_count > 64:
            raise LayoutError("obstacle_count 必须在 [0, 64]")
        if not math.isfinite(clearance) or clearance < 0:
            raise LayoutError("min_clearance 必须是非负有限数")

        rng = random.Random(actual_seed)
        radius = self.obstacle_radius
        limit = self.half - radius - EPS
        if limit <= 0:
            raise LayoutError("场地太小，无法放置障碍物")
        blockers = self.forbidden_blocks + self.start_stop_zones + self.station_zones
        accepted: list[Obstacle] = []
        max_attempts = 5000 + actual_count * 2500
        for index in range(actual_count):
            placed = False
            for _ in range(max_attempts):
                x = round(rng.uniform(-limit, limit), 6)
                y = round(rng.uniform(-limit, limit), 6)
                if any(circle_intersects_rect(x, y, radius, zone) for zone in blockers):
                    continue
                if (
                    math.hypot(x - self.raw_material_center[0], y - self.raw_material_center[1])
                    < self.raw_material_disc_radius + radius - EPS
                ):
                    continue
                if any(
                    math.hypot(x - item.x, y - item.y)
                    < (2.0 * radius + clearance) - EPS
                    for item in accepted
                ):
                    continue
                accepted.append(
                    Obstacle(
                        index=index,
                        x=x,
                        y=y,
                        radius_m=radius,
                        height_m=self.obstacle_height,
                        seed=actual_seed,
                    )
                )
                placed = True
                break
            if not placed:
                raise LayoutError(
                    f"seed={actual_seed} 时无法在不与禁区/站区/启停区重叠且满足净距的"
                    f"条件下放置第 {index} 个障碍物（请求 {actual_count} 个）"
                )
        return tuple(accepted)

    # ---- point and envelope checks --------------------------------------

    def check_point(
        self,
        x: float,
        y: float,
        *,
        start_zone_policy: str | None = None,
    ) -> dict[str, Any]:
        policy = self._policy(start_zone_policy)
        if not (math.isfinite(x) and math.isfinite(y)):
            raise LayoutError("点坐标必须是有限数")
        kind = self.classify_point(x, y)
        start_hit = kind == "start_stop"
        policy_ok = True
        if start_hit and policy == "deny":
            policy_ok = False
        violations: list[str] = []
        if kind == "outside_field":
            violations.append("outside_field")
        elif kind == "forbidden":
            violations.append("forbidden")
        elif kind == "station":
            violations.append("station")
        elif start_hit and not policy_ok:
            violations.append("start_zone_policy:deny")
        collision_hits = self._collision_hits(x, y, 0.0, 0.0, 0.0)
        violations.extend(f"collision:{name}" for name in collision_hits)
        return {
            "kind": "point",
            "center_m": [round(x, 9), round(y, 9)],
            "classification": kind,
            "collision_overlaps": collision_hits,
            "start_zone_policy": policy,
            "allowed": not violations,
            "violations": violations,
        }

    def check_robot_pose(
        self,
        x: float,
        y: float,
        yaw_rad: float,
        *,
        length: float | None = None,
        width: float | None = None,
        start_zone_policy: str | None = None,
    ) -> dict[str, Any]:
        """Check the complete rotated rectangular envelope, not just its centre."""
        policy = self._policy(start_zone_policy)
        actual_length = self.robot_length if length is None else float(length)
        actual_width = self.robot_width if width is None else float(width)
        if not all(math.isfinite(value) for value in (x, y, yaw_rad, actual_length, actual_width)):
            raise LayoutError("位姿和包络尺寸必须是有限数")
        if actual_length <= 0 or actual_width <= 0:
            raise LayoutError("机器人包络长宽必须为正数")

        footprint = rotated_rectangle((x, y), actual_length, actual_width, yaw_rad)
        fully_inside = all(self.inside_field(px, py) for px, py in footprint)
        center_inside = self.inside_field(x, y)

        forbidden_hits = [
            zone for zone in self.forbidden_blocks if polygons_intersect(footprint, zone.polygon)
        ]
        station_hits = [
            zone for zone in self.station_zones if polygons_intersect(footprint, zone.polygon)
        ]
        start_hits = [
            zone
            for zone in self.start_stop_zones
            if polygons_intersect(footprint, zone.polygon)
        ]

        start_policy_ok = True
        start_contained_in: list[str] = []
        if start_hits:
            if policy == "deny":
                start_policy_ok = False
            elif policy == "require_contained":
                for zone in start_hits:
                    if all(zone.contains_point(px, py) for px, py in footprint):
                        start_contained_in.append(zone.id)
                start_policy_ok = bool(start_contained_in)

        violations: list[str] = []
        if not fully_inside:
            violations.append("outside_field")
        violations.extend(f"forbidden:{zone.id}" for zone in forbidden_hits)
        violations.extend(f"station:{zone.id}" for zone in station_hits)
        if not start_policy_ok:
            violations.append(f"start_zone_policy:{policy}")
        collision_hits = self._collision_hits(x, y, yaw_rad, actual_length, actual_width)
        violations.extend(f"collision:{name}" for name in collision_hits)

        return {
            "kind": "rotated_rectangle",
            "center_m": [round(x, 9), round(y, 9)],
            "yaw_rad": round(yaw_rad, 9),
            "length_m": round(actual_length, 9),
            "width_m": round(actual_width, 9),
            "footprint_m": [[round(px, 9), round(py, 9)] for px, py in footprint],
            "center_inside_field": center_inside,
            "fully_inside_field": fully_inside,
            "forbidden_overlaps": [zone.id for zone in forbidden_hits],
            "station_overlaps": [zone.id for zone in station_hits],
            "collision_overlaps": collision_hits,
            "start_stop_overlaps": [zone.id for zone in start_hits],
            "start_zone_policy": policy,
            "start_zone_contained_in": start_contained_in,
            "allowed": not violations,
            "violations": violations,
        }

    def _collision_hits(self, x: float, y: float, yaw: float, length: float, width: float) -> list[str]:
        """Conservative planar chassis check against the actual circular solids."""
        circles = [(f"obstacle_{o.index:02d}", o.x, o.y, o.radius_m) for o in self.obstacles]
        circles.append(("turntable", *self.raw_material_center, self.raw_material_disc_radius))
        c, s = math.cos(yaw), math.sin(yaw)
        hits = []
        for name, cx, cy, radius in circles:
            dx, dy = cx - x, cy - y
            local_x, local_y = c * dx + s * dy, -s * dx + c * dy
            gap_x = max(abs(local_x) - length / 2.0, 0.0)
            gap_y = max(abs(local_y) - width / 2.0, 0.0)
            if math.hypot(gap_x, gap_y) <= radius + EPS:
                hits.append(name)
        return hits

    def _policy(self, value: str | None) -> str:
        policy = self.start_zone_policy if value is None else value
        if policy not in START_POLICIES:
            raise LayoutError(f"start_zone_policy 必须是 {sorted(START_POLICIES)} 之一")
        return policy

    # ---- summaries -------------------------------------------------------

    def material_initial_world_positions(self) -> list[Point]:
        return [material.initial_world_position for material in self.raw_material_materials]

    def materials_for_angle(self, angle_rad: float) -> list[dict[str, Any]]:
        """Return material world positions after rotating the table by angle."""
        c, s = math.cos(angle_rad), math.sin(angle_rad)
        result = []
        for material in self.raw_material_materials:
            lx, ly = material.local_position
            result.append(
                {
                    "index": material.index,
                    "color_code": material.color_code,
                    "color_name": material.color_name,
                    "position_m": [
                        round(self.raw_material_center[0] + c * lx - s * ly, 9),
                        round(self.raw_material_center[1] + s * lx + c * ly, 9),
                        round(
                            self.raw_material_height + param_size(self.params, "material_size_m") / 2.0,
                            9,
                        ),
                    ],
                    "ring_angle_rad": round(material.ring_angle_rad + angle_rad, 9),
                }
            )
        return result

    def summary(self) -> dict[str, Any]:
        raw_center = [round(self.raw_material_center[0], 9), round(self.raw_material_center[1], 9)]
        return {
            "field": {
                "size_m": [round(self.field_size, 9), round(self.field_size, 9)],
                "bounds_m": [round(value, 9) for value in self.field_bounds],
                "corridor_width_m": round(self.corridor_width, 9),
                "source": "正式规则第3页 + 图1",
                "status": "rule",
            },
            "forbidden_blocks": [zone.to_dict() for zone in self.forbidden_blocks],
            "start_stop_zones": [zone.to_dict() for zone in self.start_stop_zones],
            "stations": [
                {
                    **self.staging.to_dict(),
                    "placements_m": [
                        [round(x, 9), round(y, 9)] for x, y in self.staging_placements
                    ],
                },
                {
                    **self.roughing.to_dict(),
                    "placements_m": [
                        [round(x, 9), round(y, 9)] for x, y in self.roughing_placements
                    ],
                },
            ],
            "raw_material": {
                "center_m": raw_center,
                "disc_diameter_m": round(self.raw_material_disc_radius * 2.0, 9),
                "height_m": round(self.raw_material_height, 9),
                "period_s": round(self.raw_material_period_s, 9),
                "material_ring_radius_m": round(self.raw_material_ring_radius, 9),
                "material_size_m": param_size(self.params, "material_size_m"),
                "material_initial_phase_rad": round(self.raw_material_initial_phase_rad, 9),
                "materials": [material.to_dict() for material in self.raw_material_materials],
                "dwell_rule": "unknown",
                "experimental_dwell_s": param_size(self.params, "experimental_dwell_s"),
                "dwell_note": "规则写明停留以现场为准；当前场景连续旋转，实验停留值只作为 assumed 配置保留。",
                "source": "正式规则第4页图2（中心圆直径200 mm）+ 图1（转盘位置）；相位/尺寸为assumed",
                "status": "derived_layout",
            },
            "qr_board": {
                "center_m": [round(value, 9) for value in self.qr_board_center],
                "size_m": [round(value, 9) for value in self.qr_board_size],
                "kind": "visual_placeholder",
                "decoded": False,
                "decoder_implemented": False,
                "note": "明确命名的二维码视觉占位板；没有二维码解码，结果不得声称识别成功。",
                "source": "需求：东侧中点附近、位置可配",
                "status": "assumed",
            },
            "robot": {
                "length_m": round(self.robot_length, 9),
                "width_m": round(self.robot_width, 9),
                "height_m": round(self.robot_height, 9),
                "start_zone_policy": self.start_zone_policy,
                "source": "正式规则第2页出发包络 300 × 300 × 400 mm",
                "status": "rule",
            },
            "passable_gray": {
                "definition": "field minus the four forbidden blocks; includes central cross and outer perimeter",
                "includes_outer_perimeter": True,
                "cells": [cell.to_dict() for cell in self.passable_gray_cells],
                "source": "图1：灰色区域包括中央十字和外围",
                "status": "derived_layout",
            },
            "colors": {
                key: {
                    "name": value["name"],
                    "rgb": [round(float(component), 9) for component in value["rgb"]],
                    "source": value["source"],
                    "status": value["status"],
                }
                for key, value in self.colors.items()
            },
        }


def param_size(params: Mapping[str, Any], name: str) -> float:
    return float(params[name]["value"])


def build_layout(
    config: Mapping[str, Any],
    *,
    seed: int | None = None,
    obstacle_count: int | None = None,
) -> Layout:
    """Build all arena zones from a validated configuration."""
    params = config["params"]
    field_size = param_size(params, "field_size_m")
    corridor = param_size(params, "corridor_width_m")
    block_size = param_size(params, "forbidden_block_size_m")
    start_size = param_size(params, "start_zone_size_m")
    half = field_size / 2.0

    block_center = param_size(params, "forbidden_block_center_abs_m")
    forbidden: list[Rect] = []
    for label, sx, sy in (
        ("NE", 1.0, 1.0),
        ("NW", -1.0, 1.0),
        ("SW", -1.0, -1.0),
        ("SE", 1.0, -1.0),
    ):
        forbidden.append(
            Rect(
                id=f"forbidden_{label.lower()}",
                label=f"淡黄色禁行块 {label}",
                kind="forbidden",
                center=(sx * block_center, sy * block_center),
                size=(block_size, block_size),
                source="图1：四块 450 mm 方块与中央 400 mm 车道相接",
                status="derived_layout",
            )
        )

    start_x = param_size(params, "start_zone_center_x_m")
    start_y = param_size(params, "start_zone_center_abs_y_m")
    start_zones = (
        Rect(
            id="start_top",
            label="右上启停区",
            kind="start_stop",
            center=(start_x, start_y),
            size=(start_size, start_size),
            source="图1：右上 300 mm 启停区",
            status="derived_layout",
        ),
        Rect(
            id="start_bottom",
            label="右下启停区",
            kind="start_stop",
            center=(start_x, -start_y),
            size=(start_size, start_size),
            source="图1：右下 300 mm 启停区",
            status="derived_layout",
        ),
    )

    long_side = param_size(params, "station_long_m")
    short_side = param_size(params, "station_short_m")
    staging = Rect(
        id="staging",
        label="暂存区",
        kind="station",
        center=(param_size(params, "staging_center_x_m"), param_size(params, "staging_center_y_m")),
        size=(short_side, long_side),
        source="图1：西侧中点 580 mm（沿 y）× 150 mm（沿 x）",
        status="derived_layout",
    )
    roughing = Rect(
        id="roughing",
        label="粗加工区",
        kind="station",
        center=(param_size(params, "roughing_center_x_m"), param_size(params, "roughing_center_y_m")),
        size=(long_side, short_side),
        source="图1：南侧中点 580 mm（沿 x）× 150 mm（沿 y）",
        status="derived_layout",
    )

    spacing = param_size(params, "placement_spacing_m")
    staging_placements = tuple(
        (staging.center[0], staging.center[1] + offset)
        for offset in (-spacing, 0.0, spacing)
    )
    roughing_placements = tuple(
        (roughing.center[0] + offset, roughing.center[1])
        for offset in (-spacing, 0.0, spacing)
    )

    raw_center = (
        param_size(params, "raw_material_center_x_m"),
        param_size(params, "raw_material_center_y_m"),
    )
    disc_radius = param_size(params, "raw_material_disc_diameter_m") / 2.0
    raw_height = param_size(params, "raw_material_height_m")
    period = param_size(params, "turntable_period_s")
    ring_radius = param_size(params, "material_ring_radius_m")
    phase = math.radians(param_size(params, "material_initial_phase_deg"))
    material_size = param_size(params, "material_size_m")
    color_codes = (1, 2, 3)
    materials: list[Material] = []
    for index, code in enumerate(color_codes):
        angle = phase + 2.0 * math.pi * index / 3.0
        local = (ring_radius * math.cos(angle), ring_radius * math.sin(angle))
        materials.append(
            Material(
                index=index,
                color_code=code,
                color_name=str(config["colors"][str(code)]["name"]),
                rgb=tuple(float(value) for value in config["colors"][str(code)]["rgb"]),
                ring_angle_rad=angle,
                local_position=local,
                initial_world_position=(
                    raw_center[0] + local[0],
                    raw_center[1] + local[1],
                ),
            )
        )

    qr_center = (
        param_size(params, "qr_board_center_x_m"),
        param_size(params, "qr_board_center_y_m"),
        param_size(params, "qr_board_center_z_m"),
    )
    qr_size = (
        param_size(params, "qr_board_thickness_m"),
        param_size(params, "qr_board_width_m"),
        param_size(params, "qr_board_height_m"),
    )

    if seed is not None and (isinstance(seed, bool) or not isinstance(seed, int)):
        raise LayoutError("seed 必须是整数")
    if obstacle_count is not None and (
        isinstance(obstacle_count, bool) or not isinstance(obstacle_count, int)
    ):
        raise LayoutError("obstacle_count 必须是整数")
    seed_value = int(config["scenario"]["seed"] if seed is None else seed)
    count_value = int(
        config["scenario"]["obstacle_count"] if obstacle_count is None else obstacle_count
    )
    layout = Layout(
        field_size=field_size,
        corridor_width=corridor,
        forbidden_blocks=tuple(forbidden),
        start_stop_zones=start_zones,
        staging=staging,
        roughing=roughing,
        staging_placements=staging_placements,
        roughing_placements=roughing_placements,
        raw_material_center=raw_center,
        raw_material_disc_radius=disc_radius,
        raw_material_height=raw_height,
        raw_material_period_s=period,
        raw_material_ring_radius=ring_radius,
        raw_material_initial_phase_rad=phase,
        raw_material_materials=tuple(materials),
        qr_board_center=qr_center,
        qr_board_size=qr_size,
        robot_length=param_size(params, "robot_length_m"),
        robot_width=param_size(params, "robot_width_m"),
        robot_height=param_size(params, "robot_height_m"),
        start_zone_policy=str(config["robot"]["start_zone_policy"]),
        seed=seed_value,
        obstacle_count=count_value,
        obstacle_radius=param_size(params, "obstacle_diameter_m") / 2.0,
        obstacle_height=param_size(params, "obstacle_height_m"),
        obstacle_min_clearance=param_size(params, "obstacle_min_clearance_m"),
        colors=config["colors"],
        params=params,
    )
    layout.passable_gray_cells = tuple(_build_passable_cells(layout, block_size))
    return layout


def _build_passable_cells(layout: Layout, block_size: float) -> list[Rect]:
    half = layout.half
    block_inner = layout.corridor_width / 2.0
    block_outer = layout.forbidden_blocks[0].center[0] + block_size / 2.0
    xs = sorted({-half, -block_outer, -block_inner, block_inner, block_outer, half})
    ys = sorted({-half, -block_outer, -block_inner, block_inner, block_outer, half})
    cells: list[Rect] = []
    for x0, x1 in zip(xs, xs[1:]):
        for y0, y1 in zip(ys, ys[1:]):
            if x1 - x0 <= EPS or y1 - y0 <= EPS:
                continue
            center = ((x0 + x1) / 2.0, (y0 + y1) / 2.0)
            if any(zone.contains_point(*center) for zone in layout.forbidden_blocks):
                continue
            cells.append(
                Rect(
                    id=f"gray_{len(cells):02d}",
                    label="灰色通行单元",
                    kind="passable_gray",
                    center=center,
                    size=(x1 - x0, y1 - y0),
                    source="图1：整场减去四块禁行块，包含外围",
                    status="derived_layout",
                )
            )
    return cells


def effective_config(
    config: Mapping[str, Any],
    layout: Layout,
    obstacles: Sequence[Obstacle],
) -> dict[str, Any]:
    """Canonical effective scenario, including sampled obstacle positions."""
    return {
        "schema": "car_arena_effective/v1",
        "config": config,
        "scenario": {
            "seed": layout.seed,
            "obstacle_count": layout.obstacle_count,
            "obstacle_min_clearance_m": layout.obstacle_min_clearance,
            "obstacle_source": "random draw not frozen; deterministic sample from seed",
            "obstacles": [obstacle.to_dict() for obstacle in obstacles],
        },
        "layout": layout.summary(),
    }


def assert_obstacles_legal(layout: Layout, obstacles: Iterable[Obstacle]) -> None:
    """Defensive re-check used by tests and the generator."""
    blockers = layout.forbidden_blocks + layout.start_stop_zones + layout.station_zones
    items = list(obstacles)
    if len(items) != layout.obstacle_count:
        raise LayoutError("障碍物数量与请求不一致")
    for item in items:
        if not layout.inside_field(item.x, item.y):
            raise LayoutError(f"{item.index} 号障碍物在场地外")
        if item.x - item.radius_m < -layout.half - EPS or item.x + item.radius_m > layout.half + EPS:
            raise LayoutError(f"{item.index} 号障碍物圆周越出场地")
        if item.y - item.radius_m < -layout.half - EPS or item.y + item.radius_m > layout.half + EPS:
            raise LayoutError(f"{item.index} 号障碍物圆周越出场地")
        for zone in blockers:
            if circle_intersects_rect(item.x, item.y, item.radius_m, zone):
                raise LayoutError(f"{item.index} 号障碍物与 {zone.id} 重叠")
        if (
            math.hypot(
                item.x - layout.raw_material_center[0],
                item.y - layout.raw_material_center[1],
            )
            < layout.raw_material_disc_radius + item.radius_m - EPS
        ):
            raise LayoutError(f"{item.index} 号障碍物与原料转盘重叠")
    for i, first in enumerate(items):
        for second in items[i + 1 :]:
            required = 2.0 * first.radius_m + layout.obstacle_min_clearance
            if math.hypot(first.x - second.x, first.y - second.y) < required - EPS:
                raise LayoutError(
                    f"障碍物 {first.index} 与 {second.index} 重叠或净距不足"
                )


def build_layout_with_obstacles(
    config: Mapping[str, Any],
    *,
    seed: int | None = None,
    obstacle_count: int | None = None,
) -> tuple[Layout, tuple[Obstacle, ...]]:
    layout = build_layout(config, seed=seed, obstacle_count=obstacle_count)
    obstacles = layout.sample_obstacles()
    assert_obstacles_legal(layout, obstacles)
    layout.obstacles = obstacles
    return layout, obstacles
