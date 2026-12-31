"""Independently score parked lidar fixes and route clearances from a Webots run.

Run with python -m simulation.webots.mecanum.station_lidar_audit RUN_DIR.
Truth is read only here, after the controller has exited.
"""
from collections import Counter
import csv
import json
import math
import sys
from statistics import median
from pathlib import Path

from ..arena.layout import polygons_intersect, rotated_rectangle
from .scene import fixture_layout
from .station_policy import SKIPPED_STOPS


def _truth_pose(frame):
    basis = frame["base_orientation"]
    return (*frame["base_position"][:2], math.atan2(basis[3], basis[0]))


def _point_box_gap(point, center, half, cosine, sine):
    x, y = point[0] - center[0], point[1] - center[1]
    dx = max(abs(cosine*x + sine*y) - half[0], 0.)
    dy = max(abs(-sine*x + cosine*y) - half[1], 0.)
    return math.hypot(dx, dy)


def footprint_clearances(pose, layout, length, width):
    """Exact planar distances of the given envelope to the fixture guard geometry.

    Touching or overlapping geometry reports zero free space. The boundary
    guard independently records attempts to cross the envelope.
    """
    x, y, yaw = pose
    corners = rotated_rectangle((x, y), length, width, yaw)
    half = (length/2, width/2)
    cosine, sine = math.cos(yaw), math.sin(yaw)
    gaps = {"field_edge": max(0., layout.half - max(max(abs(i), abs(j)) for i, j in corners))}
    for zone in (*layout.forbidden_blocks, *layout.station_zones):
        if polygons_intersect(corners, zone.polygon):
            gaps[zone.id] = 0.
        else:
            # For disjoint convex rectangles a closest pair has at least one vertex.
            a = min(_point_box_gap(vertex, zone.center, zone.half, 1., 0.) for vertex in corners)
            b = min(_point_box_gap(vertex, (x, y), half, cosine, sine) for vertex in zone.polygon)
            gaps[zone.id] = min(a, b)
    circles = [("turntable", *layout.raw_material_center, layout.raw_material_disc_radius)]
    circles.extend((f"obstacle_{o.index:02d}", o.x, o.y, o.radius_m) for o in layout.obstacles)
    for name, cx, cy, radius in circles:
        gap = _point_box_gap((cx, cy), (x, y), half, cosine, sine)
        gaps[name] = max(0., gap - radius)
    return gaps


# STEP-projected radar_head and radar_bracket AABB in their stored pose (metres).
FOLDED_CENTER = ((.098319 + .146500) / 2, (-.026534 + .076748) / 2)
FOLDED_SIZE = (.146500 - .098319, .076748 + .026534)
PIVOT = (.132500, .062694297)
SWEEP_RADIUS = .089273  # Farthest XY vertex from the horn axis (either mesh).


def _transform_pose(pose, local_xy):
    x, y, yaw = pose
    dx, dy = local_xy
    c, s = math.cos(yaw), math.sin(yaw)
    return x+c*dx-s*dy, y+s*dx+c*dy, yaw


def deployment_clearance(pose, layout):
    """Lower bound for the moving head and bracket, enclosing every servo angle."""
    x, y, _ = _transform_pose(pose, PIVOT)
    gaps = {"field_edge": layout.half - max(abs(x), abs(y)) - SWEEP_RADIUS}
    for zone in (*layout.forbidden_blocks, *layout.station_zones):
        gaps[zone.id] = _point_box_gap((x, y), zone.center, zone.half, 1., 0.) - SWEEP_RADIUS
    gaps["turntable"] = math.dist((x, y), layout.raw_material_center) - layout.raw_material_disc_radius - SWEEP_RADIUS
    for o in layout.obstacles:
        gaps[f"obstacle_{o.index:02d}"] = math.hypot(x-o.x, y-o.y) - o.radius_m - SWEEP_RADIUS
    name = min(gaps, key=gaps.get)
    return {"closest": name, "conservative_gap_m": gaps[name]}


def route_clearances(judge, layout, params):
    """Report observed 32 ms samples for the 1 mm inflated guard footprint."""
    routes = {}
    for frame in judge:
        state = frame["state"]
        if not state.endswith("_route"):
            continue
        key = (frame["batch"], state)
        if key not in routes:
            routes[key] = {"batch": key[0], "route": state, "samples": 0,
                           "min_by_object_m": {}, "minimum_m": None, "folded_minimum_m": None}
        record = routes[key]
        record["samples"] += 1
        pose = _truth_pose(frame)
        gaps = footprint_clearances(pose, layout, params["length_m"] + .002, params["width_m"] + .002)
        folded = footprint_clearances(_transform_pose(pose, FOLDED_CENTER), layout, *FOLDED_SIZE)
        near = min(folded, key=folded.get)
        if record["folded_minimum_m"] is None or folded[near] < record["folded_minimum_m"]:
            record.update(folded_minimum_m=folded[near], folded_closest=near, folded_closest_time_s=frame["time_s"])
        for name, gap in gaps.items():
            if record["minimum_m"] is None or gap < record["minimum_m"]:
                record.update(minimum_m=gap, closest=name, closest_time_s=frame["time_s"], closest_pose=pose)
            old = record["min_by_object_m"].get(name, math.inf)
            record["min_by_object_m"][name] = min(old, gap)
    return list(routes.values())


def _key(time_s):
    return round(float(time_s), 7)


def _angle_error(a, b):
    return abs(math.remainder(a-b, 2*math.pi))


def _primary_angle(station, short_stations):
    return math.pi/3 if station in short_stations else math.pi/2


def scan_schedule(policy, batches, stops, short_stations=()):
    expected = [(1, "launch"), (1, "read_code_route")]
    skipped = SKIPPED_STOPS.get(policy, ())
    per_batch = [s for s in ("raw_route", "roughing_route", "staging_route") if s not in skipped]
    for batch in range(1, batches + 1):
        expected.extend((batch, station) for station in per_batch)
    if "return_route" not in skipped:
        expected.append((batches, "return_route"))
    accepted = [(s["batch"], s["station"]) for s in stops if s["accepted"]]
    primary = [(s["batch"], s["station"]) for s in stops
               if math.isclose(s.get("target_angle_rad", math.pi/2), _primary_angle(s["station"], short_stations))]
    return {"policy": policy, "expected": expected, "accepted": accepted, "primary_attempts": primary,
            "missing_stops": list((Counter(expected) - Counter(accepted)).elements()),
            "extra_attempts": list((Counter(primary) - Counter(expected)).elements()),
            "matches": policy in SKIPPED_STOPS and accepted == primary == expected}


def score_stop(stop, scans, truth, wheels, period_s, previous=None, short_stations=()):
    times = [_key(t) for t in stop["frame_times_s"]]
    applied = _key(stop["time_s"])
    angle = stop.get("target_angle_rad", math.pi/2)
    primary = _primary_angle(stop["station"], short_stations)
    fallback = math.pi/2 if primary == math.pi/3 else math.pi/3
    retry = math.isclose(angle, fallback, rel_tol=0., abs_tol=1e-7)
    same_stop_retry = bool(retry and previous and not previous["accepted"] and
                           previous["station"] == stop["station"] and previous.get("batch") == stop.get("batch") and
                           math.isclose(previous.get("target_angle_rad", math.pi/2), primary) and
                           previous["frame_times_s"] and times and previous["time_s"] < times[0])
    before, after = stop["before_pose"], stop["after_pose"]
    accepted = stop["accepted"]
    station = stop["station"]
    frame_keys = [(station, t) for t in times]
    facts = {"station": station, "time_s": applied, "accepted": accepted,
             "target_angle_rad": angle, "frame_count": len(times), "reason": stop.get("reason")}
    checks = {"permitted_target_angle": retry or math.isclose(angle, primary, rel_tol=0., abs_tol=1e-7),
              "retry_follows_rejected_group": not retry or same_stop_retry,
              "decision_poses_finite": all(len(pose) == 3 and all(math.isfinite(x) for x in pose)
                                           for pose in (before, after)),
              "distinct_new_frames": len(times) == 3 and times[-1] <= applied and
                                     all(b-a >= period_s-1e-6 for a, b in zip(times, times[1:])),
              "frame_records_present": bool(frame_keys) and all(key in scans for key in frame_keys),
              "truth_and_encoders_present": applied in truth and bool(times) and
                                            all(t in truth and t in wheels for t in times),
              "rejected_fix_preserves_pose": accepted or before == after,
              "heading_from_imu": _angle_error(before[2], after[2]) <= 1e-8}
    if not checks["truth_and_encoders_present"] or not checks["decision_poses_finite"]:
        return {**facts, "checks": checks}
    start = _key(previous["frame_times_s"][0]) if same_stop_retry else times[0]
    checks["window_start_has_truth"] = start in truth
    if start not in truth:
        return {**facts, "checks": checks}
    window = sorted(t for t in truth if start <= t <= applied)
    ref = _truth_pose(truth[start])
    actual = _truth_pose(truth[applied])
    drift = max(math.dist(_truth_pose(truth[t])[:2], ref[:2]) for t in window)
    yaw_drift = max(_angle_error(_truth_pose(truth[t])[2], ref[2]) for t in window)
    checks["window_has_encoder_evidence"] = (all(t in wheels for t in window) and
                                            all(b-a <= .032001 for a, b in zip(window, window[1:])))
    controls = [wheels[t] for t in window if t in wheels]
    peak = max(abs(float(row[f"measured_{wheel}_rad_s"])) for row in controls for wheel in ("fl", "fr", "rl", "rr"))
    cmd = max(abs(float(row[name])) for row in controls for name in ("cmd_vx", "cmd_vy", "cmd_wz"))
    old_error, new_error = math.dist(before[:2], actual[:2]), math.dist(after[:2], actual[:2])
    checks["parked_during_observation"] = drift <= .001 and yaw_drift <= .005 and peak <= .05 and cmd < 1e-8
    return {**facts, "checks": checks, "regressed_over_3mm": accepted and new_error > old_error + .003, "truth_pose_at_decision": actual, "error_before_m": old_error,
            "error_after_m": new_error, "max_position_change_m": drift, "max_heading_change_rad": yaw_drift,
            "max_measured_wheel_rad_s": peak, "max_command_component": cmd}


def parked_mount_cycle(stop, wheels):
    """Verify the twelve preceding encoder intervals, then every deployed tick."""
    cycle = stop.get("mount_cycle") or {}
    angles = cycle.get("angles", [])
    if not angles or not stop["frame_times_s"]:
        return False
    issued = angles[0]["issued_s"]
    stowed = cycle["stowed_s"]
    matching = [a for a in angles if math.isclose(a["target_rad"], stop["target_angle_rad"])]
    if (len(matching) != 1 or _key(issued) != _key(cycle["wheels_still_s"])
            or not cycle["start_s"] <= issued <= stowed or abs(cycle["stowed_angle_rad"]) > .003
            or not matching[0]["at_angle_s"] < stop["frame_times_s"][0] <= stop["time_s"] <= stowed):
        return False
    # Each trajectory row measures the shaft displacement ending at its stamp.
    span = (stowed-issued)/.032
    if abs(span-round(span)) > 1e-5:
        return False
    for index in range(-11, round(span)+1):
        row = wheels.get(_key(issued + index*.032))
        if row is None or any(float(row[key]) != 0 for key in ("cmd_vx", "cmd_vy", "cmd_wz")):
            return False
        if not all(abs(float(row[f"measured_{w}_rad_s"])) * .032 <= .001 + 1e-9
                   for w in ("fl", "fr", "rl", "rr")):
            return False
    return True


def replay_stop(stop, scans, layout, spec, *, roughing_arc_fit=False):
    """Recompute extrinsics, individual fits and their agreement from raw scan XY."""
    from .lidar_mount import extrinsics
    from .station_lidar_match import credible_roughing_fit, match_station_scan
    landmarks = [{"name": "turntable_rim", "center_m": layout.raw_material_center,
                  "radius_m": layout.raw_material_disc_radius}]
    target = stop.get("target_angle_rad", math.pi/2)
    if not any(math.isclose(target, a, rel_tol=0., abs_tol=1e-7) for a in (math.pi/2, math.pi/3)):
        return False
    verified = True
    poses = []
    fits = []
    resolutions = []
    for time_s in stop["frame_times_s"]:
        frame = scans.get((stop["station"], _key(time_s)))
        if frame is None:
            return False
        cloud = frame["points_xy"]
        if len(cloud) != spec["horizontal_resolution"] or not all(
            p is None or len(p) == 2 and all(math.isfinite(v) for v in p) for p in cloud
        ):
            return False
        angle = frame["angle_rad"]
        sx, sy, _, yaw = extrinsics(angle)
        sensor = (sx, sy, yaw)
        if not math.isfinite(angle) or abs(angle - target) > .003 or math.dist(frame["sensor_pose_body"], sensor) > 1e-7:
            return False
        fit = match_station_scan(cloud, frame["before_pose"], sensor, landmarks)
        logged = frame["matches"]
        verified &= fit["accepted"] == logged["accepted"] and fit["reason"] == logged["reason"]
        verified &= math.dist(fit["pose"], logged["pose"]) < 1e-6
        if fit["accepted"]:
            verified &= [m["landmark"] for m in fit["matches"]] == [m["landmark"] for m in logged["matches"]]
            poses.append(fit["pose"])
            fits.append(fit)
            if "unresolvable_m" in logged:
                if abs(fit["unresolvable_m"] - logged["unresolvable_m"]) > 1e-7:
                    return False
                resolutions.append(fit["unresolvable_m"])
    if len(poses) != 3:
        return verified and not stop["accepted"]
    xy = [median(p[i] for p in poses) for i in (0, 1)]
    agree = max(math.dist(xy, p[:2]) for p in poses) <= .004
    if stop["accepted"]:
        shift = math.dist(xy, stop["before_pose"][:2])
        within_resolution = len(resolutions) == 3 and shift <= median(resolutions)
        if within_resolution:
            if (roughing_arc_fit and stop["station"] == "roughing_route"
                    and credible_roughing_fit(fits, xy, shift)):
                expected = [*xy, stop["before_pose"][2]]
                return (verified and agree and stop["reason"] == "roughing_arc_fit"
                        and math.dist(expected, stop["after_pose"]) < 1e-6)
            return verified and agree and stop["reason"] == "within_resolution" and stop["before_pose"] == stop["after_pose"]
        return verified and agree and stop["reason"] == "three_agree" and math.dist(xy, stop["after_pose"][:2]) < 1e-6
    return verified and not agree


def central_handoffs(routes, layout, params, profile):
    from .planner import Planner
    planner = Planner(layout, params, linear_limit=profile["linear_m_s"], yaw_limit=profile["yaw_rad_s"])
    for route in routes:
        legs = route["legs"]
        for index, leg in enumerate(legs):
            if "continued_to" not in leg:
                continue
            if index+1 == len(legs):
                return False
            following = legs[index+1]
            actual, target, continuation = leg["actual"], leg["target"], leg["continued_to"]
            if (leg["arrived"] or target[:2] not in ([0., 0.], [0., .89]) or following["target"] != continuation
                    or following["plan"]["path"][0] != actual
                    or math.dist(actual[:2], target[:2]) > profile["transit_handoff_m"]
                    or _angle_error(actual[2], target[2]) > .04 or not planner.edge_allowed(actual, continuation)):
                return False
    return True


def audit(folder):
    folder = Path(folder)
    required = ["run_meta.json", "handling_result.json", "mecanum/scene.json", "handling_judge.json", "trajectory.csv"]
    missing = [name for name in required if not (folder/name).is_file()]
    if missing:
        return {"ok": False, "outcome": "missing_runtime_evidence", "missing": missing}
    def read_json(name):
        return json.loads((folder/name).read_text(encoding="utf-8"))
    result = read_json("handling_result.json")
    evidence = result.get("station_lidar", {})
    if not evidence.get("enabled"):
        return {"ok": False, "outcome": "station_lidar_disabled"}
    scene = read_json("mecanum/scene.json")
    judge = read_json("handling_judge.json")
    truth = {_key(frame["time_s"]): frame for frame in judge}
    with (folder/"trajectory.csv").open(encoding="utf-8", newline="") as stream:
        wheels = {_key(row["time_s"]): row for row in csv.DictReader(stream)}
    scan_path = folder/"station_scans.jsonl"
    scans = {}
    if scan_path.is_file():
        with scan_path.open(encoding="utf-8") as stream:
            for line in stream:
                frame = json.loads(line)
                key = (frame["station"], _key(frame["time_s"]))
                if key in scans:
                    raise ValueError(f"Duplicate archived scan {key}")
                scans[key] = frame
    stops = evidence.get("stops", [])
    period_s = scene["navigation_lidar"]["sample_period_ms"] / 1000
    profile = scene["handling"].get("motion_profile", {})
    short_stations = profile.get("short_lidar_stations", ())
    decisions = [score_stop(s, scans, truth, wheels, period_s, previous, short_stations)
                 for s, previous in zip(stops, [None, *stops])]
    policy = scene["handling"].get("station_policy", "all")
    schedule = scan_schedule(policy, result["batches_requested"], stops, short_stations)
    requested = read_json("run_meta.json")["request"].get("station_policy", "all")
    policy_matches = requested == evidence.get("policy", "all") == policy
    layout, _ = fixture_layout(scene["arena"])
    routes = route_clearances(judge, layout, scene["robot"]["params"])
    for stop, decision in zip(stops, decisions):
        if profile.get("reuse_parked_encoders"):
            decision["checks"]["parked_before_deployment_through_stow"] = parked_mount_cycle(stop, wheels)
        wanted_state = "station_launch" if stop["station"] == "launch" else stop["station"]
        decision["checks"]["actual_station_at_observation"] = all(
            _key(t) in truth and truth[_key(t)]["state"] == wanted_state and truth[_key(t)]["batch"] == stop["batch"]
            for t in stop["frame_times_s"]
        )
        decision["checks"]["raw_scans_and_applied_fix_replay"] = replay_stop(
            stop, scans, layout, scene["navigation_lidar"],
            roughing_arc_fit=scene["handling"].get("motion_profile", {}).get("roughing_arc_fit", False),
        )
        if "truth_pose_at_decision" in decision:
            decision["mount_sweep"] = deployment_clearance(decision["truth_pose_at_decision"], layout)
    guard_rows = [row for row in wheels.values() if row["violations"].strip()]
    used_scans = [(s["station"], _key(t)) for s in stops for t in s["frame_times_s"]]
    terminal = wheels[max(wheels)] if wheels else {}
    terminal_speeds = [float(terminal.get(f"measured_{w}_rad_s", math.inf)) for w in ("fl", "fr", "rl", "rr")]
    checks = {"terminal_wheels_stopped": max(map(abs, terminal_speeds)) <= .05,
              "only_scan_at_logged_stops": set(used_scans) == set(scans) and len(used_scans) == len(scans),
              "task_completed": result["ok"] and any(e["state"] == "complete" for e in result["events"]),
              "required_stations_accepted_in_order": policy_matches and schedule["matches"],
              "parked_decisions_verified": bool(decisions) and all(all(d["checks"].values()) for d in decisions),
              "route_truth_recorded": bool(routes), "no_chassis_guard_hits": not guard_rows and result["guard_hits"] == 0}
    if profile.get("central_handoff"):
        checks["central_handoffs_swept_from_odometry"] = central_handoffs(
            result["routes"], layout, scene["robot"]["params"], profile)
    garage_errors = []
    if profile.get("garage_camera"):
        from .garage_corner import audit_garage
        checks["parked_garage_edges_replay"] , garage_errors = audit_garage(folder,result,truth,wheels,layout)
    return {"ok": all(checks.values()), "garage_axis_errors_m": garage_errors,
            "outcome": "completed" if checks["task_completed"] else "stopped_early",
            "checks": checks, "failure": result.get("failure"), "guard_rows": len(guard_rows),
            "terminal_wheel_rad_s": terminal_speeds if wheels else None,
            "scan_schedule": schedule, "station_decisions": decisions, "route_clearances": routes,
            "clearance_scope": "Judge sample times, chassis guard rectangle inflated 1 mm on every side."}


if __name__ == "__main__":
    report = audit(sys.argv[1])
    print(json.dumps(report, indent=2, allow_nan=False))
    raise SystemExit(0 if report["ok"] else 1)
