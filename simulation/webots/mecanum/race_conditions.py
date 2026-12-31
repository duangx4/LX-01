"""Reproducible, uncalibrated wheel slip and lighting for competition simulations."""
import math
import random
import re


EFFECTS = ("both", "slip", "lighting", "drive", "brake", "lateral", "wrist", "shadow", "latency", "full")
STEP_EFFECTS = ("both", "slip", "uniform-slip", "side-bias", "lighting")


def make_conditions(seed: int, effects: str = "both") -> dict:
    if type(seed) is not int or effects not in EFFECTS:
        raise ValueError("Race conditions require an integer seed and a supported effect")
    # Independent streams keep the same wheel and light settings for paired runs.
    wheels = random.Random(f"lx01-slip-v1/{seed}")
    lamps = random.Random(f"lx01-light-v1/{seed}")
    factors = [1.0] * 4
    if effects in ("both", "slip", "full"):
        common_loss = wheels.uniform(0.03, 0.12)
        factors = [round(1 - common_loss + wheels.uniform(-0.018, 0.018), 6)
                   for _ in range(4)]
    lighting = None
    if effects in ("both", "lighting", "full"):
        azimuth = lamps.uniform(-math.pi, math.pi)
        elevation = math.radians(lamps.uniform(25, 65))
        lighting = {
            "direction": [round(math.cos(elevation) * math.cos(azimuth), 6),
                          round(math.cos(elevation) * math.sin(azimuth), 6),
                          round(-math.sin(elevation), 6)],
            "ambient": round(lamps.uniform(0.12, 0.38), 6),
            "intensity": round(lamps.uniform(0.55, 1.0), 6),
            "fill_intensity": round(lamps.uniform(0.08, 0.20), 6),
        }
    result = {"schema": "lx01-race-conditions/v1", "seed": seed, "effects": effects,
            "wheel_order": ["fl", "fr", "rl", "rr"], "wheel_travel_factors": factors,
            "lighting": lighting}
    if effects in ("drive", "brake", "lateral", "full"):
        drive = random.Random(f"lx01-ground-v1/{seed}")
        result["drive"] = {
            "accel_tau_s": round(drive.uniform(.04, .08), 5),
            "brake_tau_s": round(drive.uniform(.07, .12), 5),
            "strip_world_y_m": round(drive.uniform(-.50, -.15), 5),
            "strip_half_width_m": round(drive.uniform(.12, .24), 5),
            "strip_lateral_loss": round(drive.uniform(.10, .30), 5),
        }
        if effects == "brake":
            result["drive"]["strip_lateral_loss"] = 0.
        if effects == "lateral":
            result["drive"].update(accel_tau_s=0., brake_tau_s=0.)
    if effects in ("wrist", "shadow", "latency", "full"):
        wrist = random.Random(f"lx01-wrist-v1/{seed}")
        result["wrist"] = {
            "latency_steps": wrist.randint(2, 3),
            "shadow_center_fraction": round(wrist.uniform(.42, .58), 5),
            "shadow_floor": round(wrist.uniform(.38, .56), 5),
            "shadow_transition_fraction": .16,
        }
        if effects == "shadow":
            result["wrist"]["latency_steps"] = 0
        if effects == "latency":
            result["wrist"]["shadow_floor"] = 1.
    if "drive" in result or "wrist" in result:
        result["schema"] = "lx01-race-conditions/v2"
    return result


def ground_wheel_deltas(deltas, conditions):
    """Scale wheel travel for the plant. The raw encoder increments stay in shaft radians."""
    if conditions is None:
        return list(deltas)
    return [delta * factor for delta, factor in
            zip(deltas, conditions["wheel_travel_factors"], strict=True)]


def make_step_conditions(seed, effects):
    """Reuse the same wheel and light draws for paired articulated-car tests."""
    if effects not in STEP_EFFECTS:
        raise ValueError("unsupported STEP disturbance")
    if effects not in ("uniform-slip", "side-bias"):
        return make_conditions(seed, effects)
    conditions = make_conditions(seed, "slip")
    fl, fr, rl, rr = conditions["wheel_travel_factors"]
    if effects == "uniform-slip":
        factors = [round((fl + fr + rl + rr) / 4, 6)] * 4
    else:
        left, right = (fl + rl) / 2, (fr + rr) / 2
        # Normalise the stronger side to unit travel to isolate side mismatch.
        best = max(left, right)
        factors = [round(left / best, 6), round(right / best, 6)] * 2
    conditions.update(effects=effects, wheel_travel_factors=factors)
    return conditions


class GroundResponse:
    """Planar body response to encoder-derived travel, with uncalibrated parameters."""
    def __init__(self, conditions):
        self.drive = (conditions or {}).get("drive")
        self.velocity = (0., 0.)
        self.strip_lateral_loss_m = 0.
        self.coast_m = 0.

    def advance(self, delta, world_y, dt):
        if self.drive is None:
            return delta
        dx, dy, yaw = delta
        cfg = self.drive
        weight = max(0., 1. - abs(world_y - cfg["strip_world_y_m"]) / cfg["strip_half_width_m"])
        lost = dy * weight * cfg["strip_lateral_loss"]
        self.strip_lateral_loss_m += abs(lost)
        target = (dx / dt, (dy - lost) / dt)
        slowing = sum(v * (t - v) for v, t in zip(self.velocity, target)) < 0
        tau = cfg["brake_tau_s" if slowing else "accel_tau_s"]
        response = -math.expm1(-dt / tau) if tau > 0 else 1.
        # Exact integral of first-order body velocity over one control sample.
        travel = tuple(t * dt + (v - t) * tau * response for v, t in zip(self.velocity, target))
        self.velocity = tuple(v + (t - v) * response for v, t in zip(self.velocity, target))
        if math.hypot(dx, dy) < 1e-10:
            self.coast_m += math.hypot(*travel)
        return (*travel, yaw)

    def report(self):
        return {"strip_lateral_loss_m": self.strip_lateral_loss_m,
                "travel_with_stationary_encoders_m": self.coast_m,
                "final_ground_speed_m_s": math.hypot(*self.velocity)}


def apply_lighting(world_text, conditions):
    """Set the lamps in the generated world so camera frames include the perturbation."""
    if conditions is None or conditions["lighting"] is None:
        return world_text
    lamp = conditions["lighting"]
    dx, dy, dz = lamp["direction"]
    lights = [
        f"DirectionalLight {{ direction {dx} {dy} {dz} ambientIntensity {lamp['ambient']} "
        f"intensity {lamp['intensity']} color 1 1 1 castShadows TRUE }}",
        f"DirectionalLight {{ direction {-dx} {-dy} {dz} ambientIntensity 0 "
        f"intensity {lamp['fill_intensity']} color 1 1 1 castShadows FALSE }}",
    ]
    pattern = re.compile(r"\bDirectionalLight\s*\{[^{}]*\}")
    count = len(pattern.findall(world_text))
    if count == 1:
        return pattern.sub(lambda match: "\n".join(lights), world_text)
    if count != 2:
        raise ValueError("Expected a sun and optional fill in the competition world")
    replacements = iter(lights)
    return pattern.sub(lambda match: next(replacements), world_text)
