"""Replay stationary STEP lidar observations independently of the live controller."""
import json
import math
from collections import defaultdict
from pathlib import Path

from .lidar_model import profile
from .lidar_mount import DEFAULT_DEPLOY_RAD, extrinsics
from .lx01_parked import FRAMES_PER_ATTEMPT, combine_frames, surveyed_landmarks
from .station_lidar_match import match_station_scan


def peak_delta(baseline, values):
    if len(baseline) != 4 or len(values) != 4 or not all(math.isfinite(a) for a in [*baseline, *values]):
        raise ValueError("invalid four-wheel feedback")
    return max(abs(a-b) for a, b in zip(baseline, values))


def audit_step_stations(folder, stops, expected):
    issues = []
    frames = defaultdict(list)
    path = Path(folder) / "step_station_scans.jsonl"
    spec = profile("stl19p")
    period_s = spec["sample_period_ms"] / 1000
    landmarks = surveyed_landmarks()
    previous_end = -1.
    total = 0
    try:
        if [s["station"] for s in stops] != list(expected) or not stops:
            issues.append("missing, extra or unordered scheduled stops")
        with path.open(encoding="utf8") as stream:
            for line in stream:
                f = json.loads(line)
                frames[(f["station"], f["start_s"])].append(f)
                total += 1
        for stop in stops:
            station = stop["station"]
            start, end = stop["start_s"], stop["end_s"]
            if not (previous_end <= start < end and abs(stop["stowed_rad"]) <= .003):
                issues.append(station + ": invalid stop interval or mount not stowed")
            previous_end = end
            baseline = stop["start_wheels_rad"]
            if not (0. <= stop["max_wheel_delta_rad"] <= .001 and peak_delta(baseline, stop["end_wheels_rad"]) <= .001):
                issues.append(station + ": wheel moved during stop")
            data = frames.pop((station, start), [])
            attempts = stop["attempts"]
            angles = [a["angle_rad"] for a in attempts]
            if (angles not in ([DEFAULT_DEPLOY_RAD], [DEFAULT_DEPLOY_RAD, math.pi / 3])
                    or len(data) != FRAMES_PER_ATTEMPT * len(attempts)):
                issues.append(station + ": incomplete scan attempts")
                continue
            prior = stop["prior"]
            last = start
            for i, attempt in enumerate(attempts):
                replay = []
                for j, f in enumerate(data[FRAMES_PER_ATTEMPT*i:FRAMES_PER_ATTEMPT*(i + 1)]):
                    timestamp = f["capture_s"]
                    if not (last < timestamp < end) or (j and abs(timestamp-last-period_s) > 1e-6):
                        issues.append(station + ": duplicate or mistimed capture")
                    last = timestamp
                    if not (0. <= f["max_wheel_delta_rad"] <= .001 and peak_delta(baseline, f["wheels_rad"]) <= .001
                            and abs(f["mount_rad"]-attempt["angle_rad"]) <= .003):
                        issues.append(station + ": capture outside stationary/deployed window")
                    sx, sy, _, yaw = extrinsics(f["mount_rad"])
                    pose = [sx, sy, yaw]
                    if (f["sensor_pose_body"] != pose or f["before_pose"] != prior or f["landmarks"] != landmarks
                            or len(f["points_xy"]) != spec["horizontal_resolution"]):
                        issues.append(station + ": prior, extrinsics, surveyed map or beam count disagrees")
                    replay.append(match_station_scan(f["points_xy"], prior, pose, landmarks))
                accepted, xyh, reason = combine_frames(replay, prior)
                if i + 1 < len(attempts) and accepted:
                    issues.append(station + ": extra attempt after acceptance")
            if not accepted or stop["accepted"] != accepted or math.dist(xyh, stop["pose"]) > 1e-8 or reason != stop["reason"]:
                issues.append(station + ": scan did not reproduce an accepted stop")
        if frames:
            issues.append("unscheduled exposures in point cloud log")
    except (ValueError, TypeError, KeyError, OSError) as error:
        issues.append(str(error))
    return dict(ok=not issues, stops=len(stops), frames=total, issues=issues)
