"""Webots mesh for the 2027 preliminary material (official drawing, Fig. 5, p. 6)."""
from __future__ import annotations

import math
from collections.abc import Sequence


# (z above the bottom, radius), in metres. Six colours share this profile.
_PROFILE = ((0.0, 0.025), (0.008, 0.025), (0.052, 0.015), (0.060, 0.015))
_SIDES = 48


def base_radius(height: float = 0.06) -> float:
    return _PROFILE[0][1] * height / _PROFILE[-1][0]


def _ring_mesh(height, profile) -> str:
    """Build closed rings in the material frame, with the origin halfway up the whole part."""
    if not math.isfinite(height) or height <= 0:
        raise ValueError("material height must be finite and positive")
    scale = height / _PROFILE[-1][0]
    angles = [math.tau * i / _SIDES for i in range(_SIDES)]
    vertices = [
        (radius * scale * math.cos(angle), radius * scale * math.sin(angle),
         z * scale - height / 2)
        for z, radius in profile
        for angle in angles
    ]
    top_start = (len(profile) - 1) * _SIDES
    bottom_center = len(vertices)
    top_center = bottom_center + 1
    vertices.extend(((0, 0, profile[0][0]*scale - height/2), (0, 0, profile[-1][0]*scale - height/2)))

    triangles = []
    for i in range(_SIDES):
        j = (i + 1) % _SIDES
        triangles.append((bottom_center, j, i))
        for ring in range(len(profile) - 1):
            a = ring * _SIDES + i
            b = ring * _SIDES + j
            triangles.extend(((a, b, b + _SIDES), (a, b + _SIDES, a + _SIDES)))
        triangles.append((top_center, top_start + i, top_start + j))
    points = ", ".join(f"{x:.10g} {y:.10g} {z:.10g}" for x, y, z in vertices)
    faces = ", ".join(f"{a} {b} {c} -1" for a, b, c in triangles)
    # Smooth circumferential facets (7.5 degrees) while retaining the tapered shoulders.
    return (
        "IndexedFaceSet {\n"
        f"  coord Coordinate {{ point [ {points} ] }}\n"
        f"  coordIndex [ {faces} ]\n"
        "  creaseAngle 0.17\n"
        "}"
    )


def material_geometry(height: float = 0.06) -> str:
    return _ring_mesh(height, _PROFILE)


def material_collision(height: float = 0.06) -> str:
    """ODE uses analytic contact faces on the 8 mm cylindrical end collars."""
    scale = height / _PROFILE[-1][0]
    pieces = [_ring_mesh(height, _PROFILE[1:3])]
    for low, high in ((_PROFILE[0], _PROFILE[1]), (_PROFILE[2], _PROFILE[3])):
        z = (low[0]+high[0])*scale/2 - height/2
        length = (high[0]-low[0])*scale
        pieces.append(
            f"Pose {{ translation 0 0 {z:.10g} children [ "
            f"Cylinder {{ radius {low[1]*scale:.10g} height {length:.10g} }} ] }}"
        )
    return "Group { children [" + "\n".join(pieces) + "] }"


def material_shape(rgb: Sequence[float], *, height: float = 0.06) -> str:
    """Return the coloured surface of the official profile."""
    if len(rgb) != 3 or not all(math.isfinite(v) and 0 <= v <= 1 for v in rgb):
        raise ValueError("material colour needs three finite values in [0, 1]")
    color = " ".join(f"{v:.9g}" for v in rgb)
    return (
        "Shape {\n"
        f"  appearance PBRAppearance {{ baseColor {color} metalness 0 roughness 0.9 }}\n"
        f"  geometry {material_geometry(height)}\n"
        "}"
    )
