"""Parked alignment on the STEP vehicle using the surveyed turntable rim."""
import json
import math
import os
from pathlib import Path
from statistics import median

from ..arena.model import load_config, param
from .lidar_model import profile, scan_options, simulated_scan
from .lidar_mount import DEFAULT_DEPLOY_RAD, MOTOR, SENSOR, extrinsics
from .perception import decode_scan
from .station_lidar_match import match_station_scan

# Exposures per parked attempt. Three is the archived default; two keeps the
# median/inconsistency checks meaningful while removing one 96 ms exposure and
# its dwell at every stop.
FRAMES_PER_ATTEMPT = max(2, int(os.environ.get("LX01_STATION_FRAMES", "3")))


def surveyed_landmarks():
    cfg = load_config(verify_rule_hash=False)
    return [dict(name="turntable_rim",
                 center_m=[param(cfg, "raw_material_center_x_m"), param(cfg, "raw_material_center_y_m")],
                 radius_m=param(cfg, "raw_material_disc_diameter_m") / 2)]


def combine_frames(frames, prior, expected=None):
    """Keep the wheel/IMU estimate when the three exposures cannot resolve a shift."""
    expected = FRAMES_PER_ATTEMPT if expected is None else expected
    if len(frames) != expected or not all(f["accepted"] for f in frames):
        words = {2: "two", 3: "three", 4: "four"}
        return False, list(prior), f"no_{words.get(expected, expected)}_matches"
    xy = [median(f["pose"][i] for f in frames) for i in (0, 1)]
    if max(math.dist(f["pose"][:2], xy) for f in frames) > .004:
        return False, list(prior), "inconsistent_scans"
    if math.dist(xy, prior[:2]) <= median(f["unresolvable_m"] for f in frames):
        return True, list(prior), "within_resolution"
    return True, [*xy, prior[2]], "three_agree"


def parked_fix(supervisor, *, step, wheel_angles, prior, station, output, wheel_check_ms=384):
    """Caller commands zero wheels and supplies its current odometry and IMU yaw.

    Only the measured pivot position, four encoders and range data enter the fix.
    A stow timeout raises, so the caller cannot resume on uncertain feedback.
    """
    dt = int(supervisor.getBasicTimeStep())
    spec = profile("stl19p")
    period = spec["sample_period_ms"]
    if period % dt:
        raise ValueError("Lidar period must be a multiple of the physics step")
    landmarks = surveyed_landmarks()
    mount = supervisor.getDevice(MOTOR)
    sensor = supervisor.getDevice(SENSOR)
    sensor.enable(dt)
    lidar = supervisor.getDevice("navigation_lidar")
    body = supervisor.getSelf()
    body.getFromProtoDef("LIDAR_CASING").setVisibility(body.getFromProtoDef("LIDAR_SENSOR"), False)
    baseline = tuple(wheel_angles())
    if len(baseline) != 4 or not all(math.isfinite(a) for a in baseline):
        raise RuntimeError("Missing parked wheel feedback")
    result = dict(station=station, prior=list(prior), start_s=supervisor.getTime(),
                  pose=list(prior), accepted=False, reason="wheels_moved", attempts=[],
                  start_wheels_rad=baseline, max_wheel_delta_rad=0.)
    trace = Path(output) / "step_station_scans.jsonl"

    wheels_still = True

    def parked_step():
        nonlocal wheels_still
        step()
        readings = tuple(wheel_angles())
        if len(readings) != 4 or not all(math.isfinite(a) for a in readings):
            raise RuntimeError("Lost parked wheel feedback")
        peak = max(abs(a-b) for a, b in zip(baseline, readings, strict=True))
        result["max_wheel_delta_rad"] = max(peak, result["max_wheel_delta_rad"])
        wheels_still &= peak <= .001
        return wheels_still

    def position(angle):
        mount.setPosition(angle)
        for _ in range(math.ceil(3000 / dt)):
            if not parked_step() and angle != 0.:
                return
            if abs(sensor.getValue() - angle) <= .003:
                return
        raise RuntimeError("STEP lidar mount failed to reach " + str(angle))

    try:
        for _ in range(math.ceil(wheel_check_ms / dt)):
            if not parked_step():
                return result
        for angle in (DEFAULT_DEPLOY_RAD, math.pi / 3):
            position(angle)
            if not wheels_still:
                return result
            fits = []
            result["attempts"].append(dict(angle_rad=angle, frames=fits))
            lidar.enable(period)
            lidar.enablePointCloud()
            try:
                for _ in range(FRAMES_PER_ATTEMPT):
                    for _ in range(period // dt):
                        if not parked_step():
                            return result
                    measured = sensor.getValue()
                    if abs(measured-angle) > .003:
                        raise RuntimeError("STEP lidar moved during exposure")
                    sx, sy, _, yaw = extrinsics(measured)
                    cloud, ranges = simulated_scan(lidar, spec)
                    hits = decode_scan(cloud, ranges, **scan_options(spec))
                    xy = [p[:2] if math.isfinite(p[0]) else None for p in hits]
                    fit = match_station_scan(xy, prior, (sx, sy, yaw), landmarks)
                    fit["time_s"] = supervisor.getTime()
                    fits.append(fit)
                    with trace.open("a", encoding="utf8") as f:
                        record = dict(station=station, before_pose=prior, sensor_pose_body=[sx, sy, yaw],
                                      points_xy=xy, landmarks=landmarks, match=fit, start_s=result["start_s"],
                                      capture_s=supervisor.getTime(), mount_rad=measured,
                                      wheels_rad=tuple(wheel_angles()), max_wheel_delta_rad=result["max_wheel_delta_rad"])
                        f.write(json.dumps(record, allow_nan=False) + "\n")
            finally:
                lidar.disablePointCloud()
                lidar.disable()
            accepted, pose, reason = combine_frames(fits, prior)
            result.update(accepted=accepted, pose=pose, reason=reason)
            if accepted:
                break
    finally:
        position(0.)
        result.update(stowed_rad=sensor.getValue(), end_s=supervisor.getTime(), end_wheels_rad=tuple(wheel_angles()))
        if not wheels_still:
            result.update(accepted=False, pose=list(prior), reason="wheels_moved")
    return result


def prepare_check(webots, folder, *, revised_step=False):
    from .lx01_pick_scene import prepare_world_files
    world, source = prepare_world_files(webots, folder, "lx01_parked_check.wbt")
    marker = "DEF LX01 Lx01 {\n  translation 0 0 0"
    if source.count(marker) != 1:
        raise ValueError("Missing LX01 start pose")
    source = source.replace(marker, "DEF LX01 Lx01 {\n  deployableLidar TRUE\n  rotation 0 0 1 1.570796327\n  translation .008911 .855457 0")
    if revised_step:
        from .manipulation_scene import replace_def
        source = source.replace('Lx01.proto"', 'Lx01Rev2.proto"').replace("DEF LX01 Lx01 {", "DEF LX01 Lx01Rev2 {")
        source = replace_def(source, "LX01_REFERENCE_PLATE", "")
    world.write_text(source, encoding="utf-8")
    return world


def run_check(supervisor, output):
    """Inject opposing initial errors into the estimator only. Score against the parked body."""
    if os.environ.get("LX01_REVISED_STEP") == "1":
        from .lx01_station_probe import run_stations
        return run_stations(supervisor, output)
    dt = int(supervisor.getBasicTimeStep())
    encoders = []
    for corner in ("fl", "fr", "rl", "rr"):
        motor = supervisor.getDevice("wheel_" + corner)
        motor.setPosition(math.inf)
        motor.setVelocity(0.)
        sensor = supervisor.getDevice("encoder_" + corner)
        sensor.enable(dt)
        encoders.append(sensor)

    def step():
        if supervisor.step(dt) < 0:
            raise RuntimeError("Webots stopped during parked check")

    step()
    trials = []
    for index, (dx, dy) in enumerate(((.025, -.018), (-.018, .025))):
        prior = [.008911 + dx, .855457 + dy, math.pi / 2]
        row = parked_fix(supervisor, step=step, wheel_angles=lambda: [s.getValue() for s in encoders],
                         prior=prior, station=f"raw_{index}", output=output)
        truth = supervisor.getSelf().getPosition()[:2]
        row.update(before_error_m=math.dist(prior[:2], truth), after_error_m=math.dist(row["pose"][:2], truth))
        trials.append(row)
    return dict(ok=all(r["accepted"] and r["after_error_m"] < .005 and abs(r["stowed_rad"]) < .003
                       for r in trials), trials=trials)
