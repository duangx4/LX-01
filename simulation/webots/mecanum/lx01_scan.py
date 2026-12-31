"""Compare an exported Webots range image to the STEP section in its export pose."""
import json
import math
from statistics import median

from .coverage import Coverage
from .lidar_model import profile


def _beam_angles(frame):
    """Fit the first beam and ordering from actual points, including finite blind-zone returns."""
    resolution = frame["horizontal_resolution"]
    step = frame["horizontal_fov_rad"] / resolution
    samples = [(i, math.atan2(p[1], p[0])) for i, p in enumerate(frame["points_sensor_m"])
               if p is not None and math.hypot(p[0], p[1]) > 0]
    if len(samples) < 3:
        raise ValueError("Too few finite point-cloud bearings to verify scan order")
    fits = []
    for direction in (-step, step):
        differences = [angle - i * direction for i, angle in samples]
        start = math.atan2(sum(map(math.sin, differences)), sum(map(math.cos, differences)))
        error = max(abs(math.remainder(delta - start, 2 * math.pi)) for delta in differences)
        fits.append((error, start, direction))
    error, start, direction = min(fits)
    if error > step / 2:
        raise ValueError("Range-image bearings do not match the captured point cloud")
    return [start + i * direction for i in range(resolution)], math.degrees(error)


def compare(frame, measurements):
    profile_data = profile("stl19p")
    sensor = frame["sensor_pose_body_4x4"]
    yaw = math.atan2(sensor[4], sensor[0])
    angles, fit_error = _beam_angles(frame)
    cad = measurements["lidar"]["ray_series"]
    references = cad["distance_mm"]
    ranges = frame["ranges_m"]
    status = frame["classification"]
    resolution = len(angles)
    if not (len(status) == len(ranges) == resolution and
            len(references) * cad["step_deg"] == 360):
        raise ValueError("Invalid ray counts")
    projected = [0.] * resolution
    used = set()
    expected = 0
    errors = []
    for angle, raw, kind in zip(angles, ranges, status):
        bearing = math.degrees(angle + yaw)
        index = round((bearing - cad["start_deg"]) / cad["step_deg"]) % len(references)
        cad_mm = references[index]
        if cad_mm is not None:
            expected += 1
            if raw is not None:
                errors.append(abs(raw * 1000 - cad_mm))
        # Coverage's first bin starts at +pi and proceeds clockwise.
        beam = math.floor((math.pi - angle) / (2 * math.pi / resolution) + 1e-7) % resolution
        used.add(beam)
        if kind == "valid":
            projected[beam] = raw
        elif kind == "no_hit":
            projected[beam] = math.inf
    if len(used) != resolution:
        raise ValueError("Scan coverage reindexing is not one-to-one")
    within_5 = sum(e <= 5 for e in errors)
    cov = Coverage((sensor[3], sensor[7]))
    now, pose = frame["time_s"], frame["body_pose_world"]
    accepted = cov.observe(projected, pose, now, sensor_yaw=yaw, expected=resolution,
                           min_range=profile_data["min_range_m"], max_range=profile_data["max_range_m"],
                           allow_unknown=True, range_margin=profile_data["range_margin_m"])
    bbox = measurements["assembly_export_pose"]
    params = {"length_m": 2 * max(abs(bbox["min"][0]), abs(bbox["max"][0])) / 1000,
              "width_m": 2 * max(abs(bbox["min"][1]), abs(bbox["max"][1])) / 1000}
    guard = {direction: cov.permits(pose, velocity, now, params) for direction, velocity in
             {"forward": (.12, 0., 0.), "reverse": (-.12, 0., 0.),
              "left": (0., .12, 0.), "right": (0., -.12, 0.)}.items()}
    return {"ok": accepted and expected > 0 and within_5 >= .90 * expected,
            "point_bearing_max_residual_deg": fit_error, "cad_occluded_beams": expected,
            "cad_occluded_angle_sampled_deg": expected * 360 / resolution,
            "those_with_finite_raw_distance": len(errors), "within_5mm": within_5,
            "median_abs_error_on_finite_mm": median(errors) if errors else None,
            "scan_accepted_by_coverage": accepted, "centered_export_envelope_m": params,
            "single_scan_sweep_queries": guard}


def audit_run(folder, project_root):
    record = project_root / "tests/records/2026-12-04-LX01-STEP/测量数据.json"
    measurements = json.loads(record.read_text(encoding="utf-8"))
    results = {}
    for name in ("initial", "driven"):
        frame = json.loads((folder / f"lidar_{name}.json").read_text(encoding="utf-8"))
        results[name] = compare(frame, measurements)
    output = {"scope": "Actual raw Webots ranges vs static STEP section. Sweep decisions replay each single scan.",
              "ok": all(r["ok"] for r in results.values()), "frames": results}
    (folder / "cad_scan_audit.json").write_text(json.dumps(output, indent=2, allow_nan=False) + "\n",
                                                  encoding="utf-8")
    return output
