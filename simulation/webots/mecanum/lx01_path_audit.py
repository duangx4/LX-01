"""Replay the fixed STEP chassis footprint against the obstacles in the actual run."""
import csv
import json
import math
from pathlib import Path
import re

from ..arena.layout import Obstacle, build_layout
from ..arena.model import load_config


def chassis_bounds(mesh_dir=None):
    if mesh_dir is None:
        mesh_dir = Path(__file__).resolve().parents[1] / "protos/meshes/lx01"
    manifest = json.loads((mesh_dir / "mesh_manifest.json").read_text(encoding="utf8"))
    groups = [*manifest["fixed_geometry_groups"], "wheel_fl", "wheel_fr", "wheel_rl", "wheel_rr"]
    boxes = [manifest["parts"][group]["bbox_mm"] for group in groups]
    return [[extreme(box[side][axis] for box in boxes) / 1000 for axis in (0, 1)]
            for side, extreme in enumerate((min, max))]


def audit_path(folder, world, *, mesh_dir=None):
    layout = build_layout(load_config(verify_rule_hash=False))
    source = world.read_text(encoding="utf8")
    obstacles = []
    for solid in re.split(r"(?m)^DEF ", source):
        if not solid.startswith("OBSTACLE_"):
            continue
        index = int(solid.split()[0].removeprefix("OBSTACLE_"))
        x, y, _ = map(float, re.search(r"translation ([^\n]+)", solid)[1].split())
        cylinder = re.search(r"boundingObject Cylinder\s*\{([^}]+)", solid)[1]
        height = float(re.search(r"height\s+(\S+)", cylinder)[1])
        radius = float(re.search(r"radius\s+(\S+)", cylinder)[1])
        obstacles.append(Obstacle(index, x, y, radius, height, layout.seed))
    layout.obstacles = tuple(obstacles)
    (xmin, ymin), (xmax, ymax) = chassis_bounds(mesh_dir)
    ox, oy = (xmax+xmin)/2, (ymax+ymin)/2
    length, width = xmax-xmin, ymax-ymin
    counts, first = {}, {}
    checked = rows = 0
    previous = None

    def inspect(pose, phase, t, parked=False):
        x, y, yaw = pose
        c, s = math.cos(yaw), math.sin(yaw)
        verdict = layout.check_robot_pose(x+c*ox-s*oy, y+s*ox+c*oy, yaw, length=length, width=width,
                                          start_zone_policy="require_contained" if parked else "allow")
        for reason in verdict["violations"]:
            counts[reason] = counts.get(reason, 0) + 1
            first.setdefault(reason, dict(phase=phase, t_s=t, pose=pose))
        return verdict

    ends = []
    with (folder / "mobile_path.csv").open(encoding="utf8", newline="") as file:
        for row in csv.DictReader(file):
            pose = tuple(float(row[k]) for k in ("x_m", "y_m", "truth_yaw"))
            t = float(row["t_s"])
            if not all(math.isfinite(a) for a in (*pose, t)) or previous and t <= previous[0]:
                raise ValueError("Invalid pose or nonmonotonic STEP path")
            if previous is None:
                ends.append(inspect(pose, row["phase"], t, parked=True)["start_zone_contained_in"])
            else:
                prev_t, old = previous
                dyaw = math.remainder(pose[2]-old[2], math.tau)
                bound = math.dist(old[:2], pose[:2]) + .5*math.hypot(length,width)*abs(dyaw)
                steps = max(1, math.ceil(bound / .002))
                for k in range(1, steps + 1):
                    a = k / steps
                    sample = (old[0]+a*(pose[0]-old[0]), old[1]+a*(pose[1]-old[1]), old[2]+a*dyaw)
                    inspect(sample, row["phase"], prev_t+a*(t-prev_t))
                checked += steps
            previous = t, pose
            last_phase = row["phase"]
            rows += 1
    if rows < 2:
        raise ValueError("Missing STEP motion trajectory")
    ends.append(inspect(previous[1], last_phase, previous[0], parked=True)["start_zone_contained_in"])
    returned = last_phase == "garage" and bool(ends[0]) and ends[0] == ends[1]
    return dict(ok=returned and not counts, returned=returned, parked_zones=ends,
                logged_poses=rows, interpolated_checks=checked, last_phase=last_phase,
                chassis_xy_bounds_m=[[xmin, ymin], [xmax, ymax]], obstacles=len(obstacles),
                violations=counts, first_violations=first,
                scope="Fixed chassis plus wheels, planar CAD bounding rectangle. Linear pose interpolation up to 2 mm of bounded corner travel between logged poses. Moving arm, tray and lidar excluded.")
