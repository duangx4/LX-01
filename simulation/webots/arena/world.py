"""Generate a self-contained Webots R2025a world for the arena.

Only built-in Webots nodes are emitted.  The world deliberately contains no
external proto declarations, imports, URLs or network resources.  Ground
markings are very thin, non-colliding visual layers placed just above the
floor; they cannot act as physical steps.
"""

from __future__ import annotations

import math
import re
from typing import Iterable, Sequence

from .material import material_geometry, material_shape
from .layout import Layout, Obstacle, param_size
from .model import ConfigError

WORLD_HEADER = "#VRML_SIM R2025a utf8"


def _n(value: float) -> str:
    if not math.isfinite(value):
        raise ConfigError(f"WBT 生成收到非有限数: {value!r}")
    text = f"{value:.9f}".rstrip("0").rstrip(".")
    if text in ("", "-0"):
        return "0"
    return text


def _vec(values: Sequence[float]) -> str:
    return " ".join(_n(float(value)) for value in values)


def _quoted(text: str) -> str:
    return str(text).replace("\\", "\\\\").replace('"', '\\"')


def _indent(text: str, spaces: int) -> str:
    prefix = " " * spaces
    return "\n".join(prefix + line if line else line for line in text.splitlines())


def _pbr(rgb: Sequence[float], *, roughness: float = 0.9, transparency: float = 0.0) -> str:
    return (
        "PBRAppearance {\n"
        f"  baseColor {_vec(rgb)}\n"
        f"  roughness {_n(roughness)}\n"
        "  metalness 0\n"
        f"  transparency {_n(transparency)}\n"
        "}"
    )


def _box_shape(size: Sequence[float], rgb: Sequence[float], *, transparency: float = 0.0) -> str:
    return (
        "Shape {\n"
        f"  appearance {_indent(_pbr(rgb, transparency=transparency), 2).lstrip()}\n"
        "  geometry Box {\n"
        f"    size {_vec(size)}\n"
        "  }\n"
        "}"
    )


def _cylinder_shape(radius: float, height: float, rgb: Sequence[float]) -> str:
    return (
        "Shape {\n"
        f"  appearance {_indent(_pbr(rgb), 2).lstrip()}\n"
        "  geometry Cylinder {\n"
        f"    height {_n(height)}\n"
        f"    radius {_n(radius)}\n"
        "    subdivision 48\n"
        "  }\n"
        "}"
    )


def _solid(
    def_name: str,
    name: str,
    translation: Sequence[float],
    children: Iterable[str],
    *,
    description: str | None = None,
    rotation: Sequence[float] | None = None,
    bounding: str | None = None,
) -> str:
    lines = [f"DEF {def_name} Solid {{", f"  translation {_vec(translation)}"]
    if rotation is not None:
        lines.append(f"  rotation {_vec(rotation)}")
    lines.append("  children [")
    for child in children:
        lines.append(_indent(child, 4))
    lines.append("  ]")
    lines.append(f'  name "{_quoted(name)}"')
    if description:
        lines.append(f'  description "{_quoted(description)}"')
    if bounding:
        lines.append(f"  boundingObject {_indent(bounding, 2).lstrip()}")
    lines.append("}")
    return "\n".join(lines)


def _floor_marker(
    def_name: str,
    name: str,
    rect_center: tuple[float, float],
    rect_size: tuple[float, float],
    *,
    lift: float,
    thickness: float,
    rgb: Sequence[float],
    description: str,
    transparency: float = 0.0,
) -> str:
    return _solid(
        def_name,
        name,
        (rect_center[0], rect_center[1], lift + thickness / 2.0),
        [_box_shape((rect_size[0], rect_size[1], thickness), rgb, transparency=transparency)],
        description=description,
    )


def _look_at_rotation(
    position: Sequence[float],
    target: Sequence[float],
    up: Sequence[float],
) -> tuple[float, float, float, float]:
    """Return Webots axis-angle for a camera whose local +x looks at target."""
    fx = target[0] - position[0]
    fy = target[1] - position[1]
    fz = target[2] - position[2]
    length = math.sqrt(fx * fx + fy * fy + fz * fz)
    if length <= 1e-12:
        raise ConfigError("相机位置与目标点重合")
    f = (fx / length, fy / length, fz / length)
    dot = f[0] * up[0] + f[1] * up[1] + f[2] * up[2]
    zx, zy, zz = up[0] - dot * f[0], up[1] - dot * f[1], up[2] - dot * f[2]
    zlen = math.sqrt(zx * zx + zy * zy + zz * zz)
    if zlen <= 1e-12:
        # The requested up vector is parallel to the view direction; choose +y.
        up = (0.0, 1.0, 0.0) if abs(f[1]) < 0.9 else (1.0, 0.0, 0.0)
        dot = f[0] * up[0] + f[1] * up[1] + f[2] * up[2]
        zx, zy, zz = up[0] - dot * f[0], up[1] - dot * f[1], up[2] - dot * f[2]
        zlen = math.sqrt(zx * zx + zy * zy + zz * zz)
    z = (zx / zlen, zy / zlen, zz / zlen)
    # y = z cross x keeps x cross y = z for the camera's local frame.
    y = (
        z[1] * f[2] - z[2] * f[1],
        z[2] * f[0] - z[0] * f[2],
        z[0] * f[1] - z[1] * f[0],
    )
    # Rotation matrix columns are local axes expressed in world coordinates.
    m = [
        [f[0], y[0], z[0]],
        [f[1], y[1], z[1]],
        [f[2], y[2], z[2]],
    ]
    trace = m[0][0] + m[1][1] + m[2][2]
    angle = math.acos(max(-1.0, min(1.0, (trace - 1.0) / 2.0)))
    if angle <= 1e-9:
        return (0.0, 0.0, 1.0, 0.0)
    if abs(angle - math.pi) <= 1e-6:
        # 180-degree case: derive the axis from the symmetric part.
        axis = (
            math.sqrt(max(0.0, (m[0][0] + 1.0) / 2.0)),
            math.sqrt(max(0.0, (m[1][1] + 1.0) / 2.0)),
            math.sqrt(max(0.0, (m[2][2] + 1.0) / 2.0)),
        )
        # Fix signs using off-diagonal terms.
        if m[0][1] + m[1][0] < 0:
            axis = (axis[0], -axis[1], axis[2])
        if m[0][2] + m[2][0] < 0:
            axis = (axis[0], axis[1], -axis[2])
        norm = math.sqrt(sum(value * value for value in axis))
        return (axis[0] / norm, axis[1] / norm, axis[2] / norm, math.pi)
    axis = (
        (m[2][1] - m[1][2]) / (2.0 * math.sin(angle)),
        (m[0][2] - m[2][0]) / (2.0 * math.sin(angle)),
        (m[1][0] - m[0][1]) / (2.0 * math.sin(angle)),
    )
    norm = math.sqrt(sum(value * value for value in axis))
    return (axis[0] / norm, axis[1] / norm, axis[2] / norm, angle)


def _camera(
    def_name: str,
    name: str,
    translation: Sequence[float],
    target: Sequence[float],
    up: Sequence[float],
    *,
    fov: float,
    width: int,
    height: int,
    near: float,
    far: float,
) -> str:
    rotation = _look_at_rotation(translation, target, up)
    return (
        f"DEF {def_name} Camera {{\n"
        f"  translation {_vec(translation)}\n"
        f"  rotation {_vec(rotation)}\n"
        f'  name "{_quoted(name)}"\n'
        f"  fieldOfView {_n(fov)}\n"
        f"  width {width}\n"
        f"  height {height}\n"
        f"  near {_n(near)}\n"
        f"  far {_n(far)}\n"
        "  antiAliasing TRUE\n"
        "}"
    )


def _material_color(layout: Layout, code: int) -> Sequence[float]:
    return layout.colors[str(code)]["rgb"]


def _qr_placeholder(layout: Layout) -> str:
    thickness, width, height = layout.qr_board_size
    cx, cy, cz = layout.qr_board_center
    front = -thickness / 2.0 - 0.001
    panel = _box_shape((thickness, width, height), (0.95, 0.95, 0.93))
    # Border bars and an X make this visibly a placeholder, not a QR symbol.
    top = (
        "Transform {\n"
        f"  translation {_vec((front, 0.0, height * 0.46))}\n"
        "  children [\n"
        + _indent(_box_shape((0.002, width * 0.92, 0.008), (0.02, 0.02, 0.02)), 4)
        + "\n  ]\n"
        "}"
    )
    bottom = (
        "Transform {\n"
        f"  translation {_vec((front, 0.0, -height * 0.46))}\n"
        "  children [\n"
        + _indent(_box_shape((0.002, width * 0.92, 0.008), (0.02, 0.02, 0.02)), 4)
        + "\n  ]\n"
        "}"
    )
    left = (
        "Transform {\n"
        f"  translation {_vec((front, -width * 0.46, 0.0))}\n"
        "  children [\n"
        + _indent(_box_shape((0.002, 0.008, height * 0.92), (0.02, 0.02, 0.02)), 4)
        + "\n  ]\n"
        "}"
    )
    right = (
        "Transform {\n"
        f"  translation {_vec((front, width * 0.46, 0.0))}\n"
        "  children [\n"
        + _indent(_box_shape((0.002, 0.008, height * 0.92), (0.02, 0.02, 0.02)), 4)
        + "\n  ]\n"
        "}"
    )
    # A large X makes the object visibly a placeholder rather than a QR code.
    diagonal_a = (
        "Transform {\n"
        f"  translation {_vec((front, 0.0, 0.0))}\n"
        "  rotation 1 0 0 0.785398163\n"
        "  children [\n"
        + _indent(_box_shape((0.002, width * 0.78, 0.012), (0.02, 0.02, 0.02)), 4)
        + "\n  ]\n"
        "}"
    )
    diagonal_b = (
        "Transform {\n"
        f"  translation {_vec((front, 0.0, 0.0))}\n"
        "  rotation 1 0 0 -0.785398163\n"
        "  children [\n"
        + _indent(_box_shape((0.002, width * 0.78, 0.012), (0.02, 0.02, 0.02)), 4)
        + "\n  ]\n"
        "}"
    )
    # Reuse one of the border bars as a horizontal separator too.
    separator = (
        "Transform {\n"
        f"  translation {_vec((front, 0.0, -height * 0.2))}\n"
        "  children [\n"
        + _indent(_box_shape((0.002, width * 0.92, 0.006), (0.02, 0.02, 0.02)), 4)
        + "\n  ]\n"
        "}"
    )
    # The placeholder board is outside the field and is held by a simple
    # visual post/base.  These are not rule dimensions and carry no collision.
    post = (
        "Transform {\n"
        f"  translation 0 0 {-(cz - 0.08):.9f}\n"
        "  children [\n"
        + _indent(_cylinder_shape(0.015, 0.16, (0.32, 0.32, 0.32)), 4)
        + "\n  ]\n"
        "}"
    )
    base = (
        "Transform {\n"
        f"  translation 0 0 {-(cz - 0.002):.9f}\n"
        "  children [\n"
        + _indent(_box_shape((0.12, 0.12, 0.004), (0.2, 0.2, 0.2)), 4)
        + "\n  ]\n"
        "}"
    )
    return _solid(
        "QR_PLACEHOLDER",
        "qr_visual_placeholder_not_decoded",
        (cx, cy, cz),
        [panel, top, bottom, left, right, diagonal_a, diagonal_b, separator, post, base],
        description=(
            "Explicit QR visual placeholder. NOT a decodable QR code. "
            "The controller performs no decoding and must not claim recognition."
        ),
    )


def build_world(
    layout: Layout,
    obstacles: Sequence[Obstacle],
    *,
    config_sha256: str,
    seed: int | None = None,
    obstacle_count: int | None = None,
) -> str:
    """Return a complete deterministic WBT document."""
    params = layout.params
    lift = param_size(params, "marking_lift_m")
    thickness = param_size(params, "marking_thickness_m")
    half = layout.half
    floor_thickness = 0.02

    parts: list[str] = [
        WORLD_HEADER,
        "# Generated parametrically from simulation/webots/arena/config/arena_config.json.",
        f"# config_sha256={config_sha256}",
        f"# seed={layout.seed if seed is None else seed} "
        f"obstacle_count={layout.obstacle_count if obstacle_count is None else obstacle_count}",
        "# Grey passable region = whole field minus four forbidden blocks; outer perimeter is passable.",
        "# All ground markings are thin non-colliding visual layers; no physical steps and no walls.",
        "# Built-in Webots nodes only; no external proto, import or network resource.",
        "",
        "WorldInfo {",
        "  info [",
        '    "2027 intelligent handling arena - arena geometry and kinematic turntable validation"',
        '    "ENU frame: origin at arena centre, +x east, +y north, +z up"',
        '    "2.4 m field, 0.4 m central cross, four 0.45 m forbidden blocks, outer grey ring passable"',
        '    "Two 0.30 m start/stop zones at (1.05, +/-1.05); stations at west and south midpoints"',
        '    "Raw-material turntable is a kinematic visual model; dwell rule unknown and not assumed in motion"',
        '    "QR board is a visual placeholder only; no decoding is implemented"',
        '    "No walls were added; Supervisor rotation is scene validation, not navigation"',
        "  ]",
        '  title "car_arena"',
        f"  basicTimeStep {int(param_size(params, 'basic_time_step_ms'))}",
        '  coordinateSystem "ENU"',
        "  lineScale 0.2",
        "}",
        "",
        "Viewpoint {",
        f"  orientation {_vec(_look_at_rotation((2.6, -2.8, 2.2), (0.0, 0.0, 0.0), (0.0, 0.0, 1.0)))}",
        "  position 2.6 -2.8 2.2",
        "  fieldOfView 1",
        "}",
        "",
        "Background {",
        "  skyColor [",
        "    0.55 0.72 0.9",
        "  ]",
        "}",
        "",
        "DirectionalLight {",
        "  ambientIntensity 0.45",
        "  color 1 1 1",
        "  direction -0.35 -0.5 -1",
        "  intensity 1.1",
        "}",
        "",
        _solid(
            "ARENA_FLOOR",
            "arena floor (2.4 m square)",
            (0.0, 0.0, -floor_thickness / 2.0),
            [_box_shape((layout.field_size, layout.field_size, floor_thickness), (0.52, 0.52, 0.52))],
            description="Neutral grey floor. The whole field is grey except the four forbidden blocks.",
            bounding=f"Box {{ size {_vec((layout.field_size, layout.field_size, floor_thickness))} }}",
        ),
    ]

    # Four pale-yellow forbidden blocks.  Thin, no bounding object.
    for zone in layout.forbidden_blocks:
        parts.append(
            _floor_marker(
                f"FORBIDDEN_{zone.id.split('_')[-1].upper()}",
                zone.label,
                zone.center,
                zone.size,
                lift=lift,
                thickness=thickness,
                rgb=(0.93, 0.88, 0.52),
                description=(
                    "Pale-yellow forbidden 0.45 m block. Derived layout from figure 1, "
                    "not an official fixed coordinate. Thin visual layer only."
                ),
            )
        )

    # Two start/stop zones.  They are permitted under the default allow policy.
    for index, zone in enumerate(layout.start_stop_zones):
        parts.append(
            _floor_marker(
                "START_TOP" if index == 0 else "START_BOTTOM",
                zone.label,
                zone.center,
                zone.size,
                lift=lift,
                thickness=thickness,
                rgb=(0.25, 0.55, 0.95),
                transparency=0.35,
                description=(
                    "0.30 m start/stop zone. Derived layout from figure 1. "
                    "Envelope entry is governed by start_zone_policy (default allow)."
                ),
            )
        )

    # Staging and roughing stations plus their three placement markers.
    for zone, placements, def_name, rgb in (
        (layout.staging, layout.staging_placements, "STAGING_ZONE", (0.2, 0.72, 0.45)),
        (layout.roughing, layout.roughing_placements, "ROUGHING_ZONE", (0.9, 0.52, 0.18)),
    ):
        parts.append(
            _floor_marker(
                def_name,
                zone.label,
                zone.center,
                zone.size,
                lift=lift,
                thickness=thickness,
                rgb=rgb,
                transparency=0.35,
                description=(
                    "Station zone, treated as non-drivable for the chassis envelope. "
                    "The arm may reach over it while the chassis remains on grey floor."
                ),
            )
        )
        for index, placement in enumerate(placements, start=1):
            marker_z = lift + thickness + thickness / 2.0
            parts.append(
                _solid(
                    f"{def_name}_PLACE_{index}",
                    f"{zone.label} placement {index}",
                    (placement[0], placement[1], marker_z),
                    [
                        _cylinder_shape(
                            param_size(params, "placement_marker_radius_m"),
                            thickness,
                            (0.95, 0.95, 0.95),
                        )
                    ],
                    description=(
                        "Visual placement centre. Three centres are 0.15 m apart; "
                        "marker radius is assumed."
                    ),
                )
            )

    # Raw-material turntable, outside the north edge by default.  It is a
    # kinematic visual transform; the three materials are its children.
    material_size = param_size(params, "material_size_m")
    turntable_z = layout.raw_material_height / 2.0
    material_local_z = layout.raw_material_height / 2.0 + material_size / 2.0
    material_children: list[str] = []
    for material in layout.raw_material_materials:
        rgb = layout.colors[str(material.color_code)]["rgb"]
        material_children.append(
            _solid(
                f"MATERIAL_{material.index}",
                f"material_{material.index}_{material.color_name}",
                (
                    material.local_position[0],
                    material.local_position[1],
                    material_local_z,
                ),
                [material_shape(rgb, height=material_size)],
                description=(
                    f"Material colour code {material.color_code} ({material.color_name}). "
                    "2027 preliminary material, Figure 5."
                ),
                bounding=material_geometry(material_size),
            )
        )
    turntable = (
        "DEF TURNTABLE Solid {\n"
        f"  translation {_vec((layout.raw_material_center[0], layout.raw_material_center[1], turntable_z))}\n"
        "  rotation 0 0 1 0\n"
        "  children [\n"
        + _indent(
            _cylinder_shape(
                layout.raw_material_disc_radius,
                layout.raw_material_height,
                (0.32, 0.32, 0.35),
            ),
            4,
        )
        + "\n"
        + "\n".join(_indent(child, 4) for child in material_children)
        + "\n  ]\n"
        '  name "raw material turntable"\n'
        '  description "Kinematic turntable: Supervisor updates rotation; three materials follow. Not vehicle dynamics."\n'
        f"  boundingObject Cylinder {{ radius {_n(layout.raw_material_disc_radius)} height {_n(layout.raw_material_height)} }}\n"
        "}"
    )
    parts.append(turntable)

    # Black obstacle cylinders from the deterministic seed/count.
    for obstacle in obstacles:
        parts.append(
            _solid(
                f"OBSTACLE_{obstacle.index:02d}",
                f"black obstacle {obstacle.index:02d}",
                (obstacle.x, obstacle.y, obstacle.height_m / 2.0),
                [
                    _cylinder_shape(
                        obstacle.radius_m, obstacle.height_m, (0.02, 0.02, 0.02)
                    )
                ],
                description=(
                    "Black cylinder phi 50 mm x 100 mm. Quantity and positions are a "
                    "seed-determined sample; the real draw is not frozen."
                ),
                bounding=(
                    f"Cylinder {{ height {_n(obstacle.height_m)} radius {_n(obstacle.radius_m)} }}"
                ),
            )
        )

    parts.append(_qr_placeholder(layout))

    # Two fixed cameras attached to the Supervisor robot.  Their positions are
    # world positions because the robot is at the origin.
    top_height = param_size(params, "camera_top_height_m")
    top = _camera(
        "TOP_CAMERA",
        "arena_top_camera",
        (0.0, 0.0, top_height),
        (0.0, 0.0, 0.0),
        (0.0, 1.0, 0.0),
        fov=param_size(params, "camera_fov_rad"),
        width=int(param_size(params, "camera_resolution_px")),
        height=int(param_size(params, "camera_resolution_px")),
        near=param_size(params, "camera_near_m"),
        far=param_size(params, "camera_far_m"),
    )
    oblique = _camera(
        "OBLIQUE_CAMERA",
        "arena_oblique_camera",
        (
            param_size(params, "camera_oblique_x_m"),
            param_size(params, "camera_oblique_y_m"),
            param_size(params, "camera_oblique_z_m"),
        ),
        (0.0, 0.0, 0.1),
        (0.0, 0.0, 1.0),
        fov=param_size(params, "camera_fov_rad"),
        width=int(param_size(params, "camera_resolution_px")),
        height=int(param_size(params, "camera_resolution_px")),
        near=param_size(params, "camera_near_m"),
        far=param_size(params, "camera_far_m"),
    )
    parts.append(
        "DEF ARENA_SUPERVISOR Robot {\n"
        "  translation 0 0 0\n"
        '  name "arena_supervisor_robot"\n'
        '  controller "arena_supervisor"\n'
        "  supervisor TRUE\n"
        "  children [\n"
        + _indent(top, 4)
        + "\n"
        + _indent(oblique, 4)
        + "\n  ]\n"
        "}"
    )

    return "\n".join(parts) + "\n"


def validate_world_text(text: str) -> list[str]:
    """Return structural problems without starting Webots."""
    problems: list[str] = []
    upper = text.upper()
    for forbidden in (r"(?m)^\s*EXTERNPROTO\b", r"(?m)^\s*IMPORT\b", r"HTTP://", r"HTTPS://"):
        if re.search(forbidden, upper):
            problems.append(f"world contains forbidden token matching {forbidden}")
    if text.count("{") != text.count("}"):
        problems.append("unbalanced braces")
    for required in (
        "DEF ARENA_FLOOR",
        "DEF FORBIDDEN_NE",
        "DEF FORBIDDEN_NW",
        "DEF FORBIDDEN_SW",
        "DEF FORBIDDEN_SE",
        "DEF START_TOP",
        "DEF START_BOTTOM",
        "DEF STAGING_ZONE",
        "DEF ROUGHING_ZONE",
        "DEF TURNTABLE",
        "DEF MATERIAL_0",
        "DEF MATERIAL_1",
        "DEF MATERIAL_2",
        "DEF QR_PLACEHOLDER",
        "DEF TOP_CAMERA",
        "DEF OBLIQUE_CAMERA",
        "DEF ARENA_SUPERVISOR",
    ):
        if required not in text:
            problems.append(f"missing {required}")
    if "controller \"arena_supervisor\"" not in text:
        problems.append("arena controller not selected")
    return problems
