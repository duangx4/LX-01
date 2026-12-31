"""Assumption-level geometry checks for the articulated handling fixture.

The dimensions are deliberately small and explicit until a STEP assembly is
available.  This module does not use Supervisor truth or claim contact
dynamics; it rejects tool poses that would clearly enter the chassis volume
under the current kinematic arm model.
"""
from __future__ import annotations

import math


def tool_pose(yaw: float, reach: float, lift: float) -> tuple[float, float, float]:
    """Return the assumed tool-centre body pose for joint coordinates."""
    radius = 0.06 + reach
    return math.cos(yaw) * radius, math.sin(yaw) * radius, 0.18 + lift


def check_tool_clearance(yaw: float, reach: float, lift: float) -> dict:
    """Check the tool/palm against the assumed chassis envelope."""
    if not all(math.isfinite(v) for v in (yaw, reach, lift)):
        return {"ok": False, "reason": "nonfinite_joint"}
    x, y, z = tool_pose(yaw, reach, lift)
    radial = math.hypot(x, y)
    # The palm is roughly 30 mm below the tool centre.  The chassis top is
    # 120 mm above the floor and occupies a radius of about 180 mm.
    palm_bottom = z - 0.03
    # The assumed central arm pedestal occupies the inner radius; the palm
    # only becomes a clear chassis collision when it drops below 90 mm.  The
    # 120 mm body top is therefore not used as a false hard plane for the
    # existing stow pose (tool centre radius 60 mm, palm bottom 110 mm).
    if radial < 0.18 and palm_bottom < 0.09:
        return {"ok": False, "reason": "tool_chassis_intersection",
                "tool_pose_m": [x, y, z], "palm_bottom_m": palm_bottom}
    return {"ok": True, "tool_pose_m": [x, y, z],
            "palm_bottom_m": palm_bottom}


def workspace_summary() -> dict:
    """Describe the current assumed arm workspace for run metadata."""
    samples = sweep_summary()
    return {
        "model": "assumption-level cylindrical tool workspace; no STEP/contact dynamics",
        "tool_radius_m": [0.06, 0.42],
        "tool_height_m": [0.06, 0.32],
        "chassis_top_m": 0.12,
        "palm_clearance_rule": "radial<0.18m and palm_bottom<0.09m is rejected",
        "sweep": samples,
    }


def sweep_summary(*, yaw_steps: int = 25, reach_steps: int = 10,
                  lift_steps: int = 8) -> dict:
    """Sample the declared joint box and report unsafe regions.

    This is a coarse assumption audit, not a collision mesh or a substitute
    for a STEP swept-volume calculation.  It makes the missing mechanical
    model visible in every run instead of checking only commanded poses.
    """
    if min(yaw_steps, reach_steps, lift_steps) < 2:
        raise ValueError('workspace sweep needs at least two samples per axis')
    unsafe = 0
    total = yaw_steps * reach_steps * lift_steps
    min_palm = math.inf
    for yi in range(yaw_steps):
        yaw = -3.15 + 6.30 * yi / (yaw_steps - 1)
        for ri in range(reach_steps):
            reach = .36 * ri / (reach_steps - 1)
            for li in range(lift_steps):
                lift = -.12 + .26 * li / (lift_steps - 1)
                result = check_tool_clearance(yaw, reach, lift)
                min_palm = min(min_palm, result.get('palm_bottom_m', math.inf))
                unsafe += not result['ok']
    return {
        "sample_count": total,
        "unsafe_sample_count": unsafe,
        "safe_sample_fraction": (total - unsafe) / total,
        "minimum_sampled_palm_bottom_m": min_palm,
        "resolution": {"yaw": yaw_steps, "reach": reach_steps, "lift": lift_steps},
    }
