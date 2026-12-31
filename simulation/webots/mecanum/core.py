"""Unit-explicit X-mecanum mapping and swept planar boundary guard."""
from __future__ import annotations
import json
import math
from pathlib import Path

from raspberry_pi.kinematics import forward, integrate, inverse, waypoint_command

CONFIG = Path(__file__).with_name("robot_config.json")

def load_robot(path=CONFIG):
    data = json.loads(Path(path).read_text(encoding="utf-8"))
    if data.get("schema") != "car_mecanum/v1" or data.get("wheel_order") != ["fl", "fr", "rl", "rr"]:
        raise ValueError("Unknown robot schema or wheel order")
    p = data["params"]
    expected = {"length_m", "width_m", "height_m", "wheel_radius_m", "wheel_width_m", "wheelbase_m", "track_m", "max_wheel_rad_s", "wheel_acceleration_rad_s2", "max_linear_m_s", "max_yaw_rad_s"}
    if set(p) != expected or any(isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) or v <= 0 for v in p.values()):
        raise ValueError("Invalid robot parameters")
    if p["length_m"] > .3 or p["width_m"] > .3 or p["height_m"] > .4:
        raise ValueError("Starting envelope exceeds 2027 rule")
    if p["wheelbase_m"] + 2*p["wheel_radius_m"] > p["length_m"] + 1e-9 or p["track_m"] + p["wheel_width_m"] > p["width_m"] + 1e-9:
        raise ValueError("Wheels exceed declared envelope")
    if p["height_m"] < max(2*p["wheel_radius_m"],.06) or p["width_m"] < .075 or p["length_m"] < .05:
        raise ValueError("Visual geometry exceeds envelope")
    for v in data["acceptance"].values():
        if not isinstance(v, (int, float)) or not math.isfinite(v) or v <= 0:
            raise ValueError("Invalid acceptance tolerance")
    return data

def guarded_step(layout, pose, displacement, p):
    # Sample <=1mm swept displacement including the furthest corner's arc.
    radius = math.hypot(p["length_m"], p["width_m"])/2
    travel = math.hypot(*displacement[:2]) + radius*abs(displacement[2])
    steps = max(1, math.ceil(travel/.001))
    if steps > 20000:
        raise ValueError("Unbounded motion increment")
    for i in range(1, steps+1):
        candidate = integrate(pose, [v*i/steps for v in displacement])
        # Inflate 1mm so a boundary thinner than a sample cannot be skipped.
        check = layout.check_robot_pose(*candidate, length=p["length_m"]+.002, width=p["width_m"]+.002)
        if not check["allowed"]:
            return tuple(pose), check["violations"]
    return integrate(pose, displacement), []
