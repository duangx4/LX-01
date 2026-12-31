"""Measure the 17 STEP surfaces at the recorded articulated vehicle poses."""
from array import array
import hashlib
import sys
import json
import math
from pathlib import Path
import re

import numpy as np

from .lidar_mount import PIVOT as RADAR_PIVOT
from .lx01_pick import PIVOT, RAIL


MESH_DIR = Path(__file__).resolve().parents[1] / "protos/meshes/lx01"
WHEELS = ("fl", "fr", "rl", "rr")
Z = (0., 0., 1.)
RAIL3 = (*RAIL, 0.)
TOL = .001
JOINTS = ("arm_yaw", "arm_lift", "arm_reach", "arm_grip", "right_follower", "tray_yaw")


def rotation(axis, angles):
    axis = np.array(axis, dtype=float)
    axis /= np.linalg.norm(axis)
    x, y, z = axis
    skew = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    c, s = np.cos(angles)[:, None, None], np.sin(angles)[:, None, None]
    return c*np.eye(3) + (1-c)*np.outer(axis, axis) + s*skew


def transform_parts(samples, jaw_z):
    """Rest vertices are already in the exported car frame. Compose joints there."""
    base = (samples[:, 4:13].reshape(-1, 3, 3), samples[:, 1:4])

    def hinge(parent, anchor, axis, angles):
        R, t = parent
        after = R @ rotation(axis, angles)
        return after, t + (R-after) @ np.asarray(anchor)

    def slide(parent, axis, values):
        R, t = parent
        return R, t + (R @ np.array(axis))*values[:, None]

    def joint(key):
        return samples[:, 18 + JOINTS.index(key)]

    transforms = dict.fromkeys(("chassis_decks", "chassis_hardware", "chassis_electronics",
                                "chassis_power", "chassis_drives"), base)
    transforms["arm_yaw"] = hinge(base, (*PIVOT, .080613254), Z, joint("arm_yaw"))
    transforms["arm_lift"] = slide(transforms["arm_yaw"], Z, joint("arm_lift"))
    transforms["arm_reach"] = slide(transforms["arm_lift"], RAIL3, joint("arm_reach"))
    for side, anchor, sensor in [("left", (-.021412,.141578,jaw_z), "arm_grip"),
                                 ("right", (.003524,.139783,jaw_z), "right_follower")]:
        transforms["jaw_"+side] = hinge(transforms["arm_reach"], anchor, RAIL3, joint(sensor))
    transforms["tray"] = hinge(base, (-.111694297,0,.079113254), Z, joint("tray_yaw"))
    radar = hinge(base, RADAR_PIVOT, Z, samples[:, 17])
    transforms["radar_head"] = transforms["radar_bracket"] = radar
    for i, wheel in enumerate(WHEELS):
        anchor = (.1015 if i < 2 else -.1015, .1107 if i % 2 == 0 else -.1107, .038113254)
        transforms["wheel_"+wheel] = hinge(base, anchor, (0.,1.,0.), samples[:, 13 + i])
    return transforms


def meshes(mesh_dir):
    parts = {}
    manifest = json.loads((mesh_dir/"mesh_manifest.json").read_text(encoding="utf8"))
    for name, spec in manifest["parts"].items():
        file = mesh_dir / spec["filename"]
        raw = file.read_bytes()
        if hashlib.sha256(raw).hexdigest() != spec["sha256"]:
            raise ValueError(f"changed mesh {name}")
        n = int.from_bytes(raw[80:84], "little")
        if n*50+84 != len(raw):
            raise ValueError(f"invalid binary STL {file.name}")
        dtype = np.dtype([("normal", "<f4", 3), ("vertices","<f4",(3,3)), ("tag","<u2")])
        parts[name] = np.frombuffer(raw, dtype=dtype, offset=84)["vertices"].astype(float)
    return parts


def capped_distance(radial, vertical):
    """Signed distance to an upright finite cylinder from radial/cap excess."""
    outside = np.hypot(np.maximum(radial, 0), np.maximum(vertical, 0))
    return outside + np.minimum(np.maximum(radial, vertical), 0)


def distances(relative, radius, half_height, extent=0.):
    # min distance over a world AABB is a lower bound on the enclosed surface.
    d = np.maximum(np.abs(relative) - extent, 0.)
    return capped_distance(np.hypot(d[..., 0], d[..., 1])-radius, d[..., 2]-half_height)


def surface_minimum(faces, transform, cylinder, best, tol=TOL):
    """Branch-and-bound over triangles and poses; witnesses are on an actual face.

    A rotated node AABB encloses all its faces. Split until its lower bound
    cannot improve the best witness by tol. A lone large face is bisected too.
    """
    R, t = transform
    center, radius, height = cylinder
    offset = t - np.array(center)
    abs_R = np.abs(R)
    value, frame = best, None
    pending = [(faces, np.arange(len(R)))]
    while pending:
        tri, idx = pending.pop()
        vertices = tri.reshape(-1, 3)
        lo, hi = vertices.min(axis=0), vertices.max(axis=0)
        mid = (lo+hi)/2
        half = (hi-lo)/2
        delta = R[idx] @ mid + offset[idx]
        lower = distances(delta, radius, height/2, abs_R[idx] @ half)
        idx = idx[lower < value-tol]
        if not len(idx):
            continue
        for witness in tri[0]:
            upper = distances(R[idx] @ witness + offset[idx], radius, height/2)
            j = int(np.argmin(upper))
            if upper[j] < value:
                value, frame = float(upper[j]), int(idx[j])
        if len(tri) == 1:
            if np.linalg.norm(hi-lo) <= tol:
                continue
            a, b, c = tri[0]
            edges = [np.linalg.norm(b-a), np.linalg.norm(c-b), np.linalg.norm(a-c)]
            a, b, c = np.roll(tri[0], -int(np.argmax(edges)), axis=0)
            ab = (a+b)/2
            children = (np.array([[a, ab, c]]), np.array([[ab,b,c]]))
        else:
            centroids = tri.mean(axis=1)
            axis = np.argmax(np.ptp(centroids, axis=0))
            n = len(tri)//2
            order = np.argpartition(centroids[:,axis], n)
            children = (tri[order[:n]], tri[order[n:]])
        pending.extend((child, idx) for child in children)
    return value, frame


def parked_envelope(parts, transforms, i, garage, display_corners=None):
    low, high = {}, {}
    for name, tri in parts.items():
        R, t = transforms[name]
        xyz = tri.reshape(-1, 3) @ R[i].T + t[i]
        low[name], high[name] = xyz.min(axis=0), xyz.max(axis=0)
    if display_corners is not None:
        R, t = transforms["chassis_decks"]
        xyz = display_corners @ R[i].T + t[i]
        low["task_display"], high["task_display"] = xyz.min(axis=0), xyz.max(axis=0)
    lo, hi = np.min(list(low.values()), axis=0), np.max(list(high.values()), axis=0)
    xmin, ymin, xmax, ymax = garage
    margins = [lo[0]-xmin, xmax-hi[0], lo[1]-ymin, ymax-hi[1]]
    return dict(bounds_m=[lo.tolist(), hi.tolist()], size_m=(hi-lo).tolist(),
                margins_m=dict(zip(("rear_x_min","front_x_max","right_y_min","left_y_max"), margins)),
                extreme_parts=[min(low, key=lambda n: low[n][0]), max(high, key=lambda n: high[n][0]),
                               min(low, key=lambda n: low[n][1]), max(high, key=lambda n: high[n][1])])


def scene_geometry(world):
    source = Path(world).read_text(encoding="utf8")
    obstacles, garages = {}, []
    for match in re.finditer(r"\bDEF (START_\w+|OBSTACLE_\d+|PICK_SOURCE) Solid\s*\{", source):
        name, start = match[1], match.end()
        end, depth = start, 1
        while depth and end < len(source):
            depth += (source[end] == "{") - (source[end] == "}")
            end += 1
        node = source[start:end]
        num = r"([-+.\deE]+)"
        xyz = tuple(map(float, re.search(r"\btranslation\s+" + r"\s+".join([num]*3), node).groups()))
        if name.startswith("START_"):
            sx, sy, _ = map(float, re.search(r"\bsize\s+" + r"\s+".join([num]*3), node).groups())
            garages.append((xyz[0]-sx/2,xyz[1]-sy/2,xyz[0]+sx/2,xyz[1]+sy/2))
        else:
            cylinder = re.search(r"boundingObject Cylinder\s*\{([^}]+)", node)[1]
            obstacles[name] = (xyz, float(re.search(r"\bradius\s+" + num, cylinder)[1]),
                               float(re.search(r"\bheight\s+" + num, cylinder)[1]))
    if not garages or "PICK_SOURCE" not in obstacles:
        raise ValueError("missing garage or raw platter in world")
    return obstacles, garages, "DEF LX01 Lx01Rev2 {" in source


def load_feedback(folder):
    """Read compact numerical feedback. A missing exposure cannot certify clearance."""
    values, phases = array("d"), []
    with (folder / "mobile_trace.jsonl").open(encoding="utf8") as f:
        for line in f:
            row = json.loads(line)
            obs = row.get("cad_pose")
            if not obs or obs["radar"] is None or None in obs["wheels"]:
                raise ValueError("missing simultaneous joint and 3D body feedback")
            values.extend((row["t"], *obs["position"], *obs["orientation"], *obs["wheels"], obs["radar"],
                           *(row["q"][key] for key in JOINTS)))
            phases.append(sys.intern(row["phase"]))
    samples = np.frombuffer(values).reshape(-1, 24)
    if len(samples) < 2 or not np.isfinite(samples).all() or np.any(np.diff(samples[:, 0]) <= 0):
        raise ValueError("invalid or nonmonotonic CAD pose samples")
    return samples, phases


def candidate_poses(R, t, center, radius, halfheight, bounds, best):
    """Drop poses whose part box already clears the incumbent surface witness."""
    mid, span = bounds
    lower = distances(R @ mid + t - center, radius, halfheight, np.abs(R) @ span)
    return np.flatnonzero(lower < best)


def representative_poses(R, t, center):
    # In the part frame an axisymmetric cylinder has only a centre and axis.
    # Within a bin their displacements are at most sqrt(3) times the respective
    # grid widths. The resulting clearance error is added to the returned bound.
    local_pos = (R.transpose(0,2,1) @ (center-t)[..., None]).squeeze(-1)
    axis = R[:, 2, :]
    cells = np.floor(np.column_stack((local_pos/.0002, axis/.001))).astype(np.int32)
    return np.unique(cells, return_index=True, axis=0)[1]


def audit_clearance(folder, world=None):
    folder = Path(folder)
    world = Path(world) if world else next((folder / "worlds").glob("*.wbt"))
    obstacles, garages, revised = scene_geometry(world)
    display_corners = None
    source = world.read_text(encoding="utf8")
    if 'name "lx01_task_display"' in source:
        match = re.search(r'Display\s*\{\s*name "lx01_task_display"\s*translation ([^\n]+).*?geometry Plane\s*\{\s*size ([^}]+)', source, re.S)
        if not match:
            raise ValueError("unrecognised task display geometry")
        center = np.array([float(v) for v in match[1].split()])
        width, height = map(float, match[2].split())
        display_corners = center + np.array([(x, y, 0) for x in (-width/2, width/2) for y in (-height/2, height/2)])
    mesh_dir = MESH_DIR.with_name("lx01_rev2") if revised else MESH_DIR
    jaw_z = .292718395 if revised else .293405
    parts = meshes(mesh_dir)
    samples, phases = load_feedback(folder)
    bounds, seeds = {}, {}
    for group, tri in parts.items():
        vertices = tri.reshape(-1,3)
        lo, hi = vertices.min(axis=0), vertices.max(axis=0)
        bounds[group] = (hi+lo)/2, (hi-lo)/2
        seeds[group] = np.vstack((vertices[vertices.argmax(axis=0)], vertices[vertices.argmin(axis=0)],
                                  vertices[np.linspace(0,len(vertices)-1,12,dtype=int)]))
    # Cheap actual-surface witnesses limit the costly search before any dense
    # frame is visited. Each recorded frame participates in the bounds below.
    indices = np.unique(np.r_[np.arange(0,len(samples),128), len(samples)-1])
    sparse = transform_parts(samples[indices], jaw_z)
    if set(parts) != set(sparse):
        raise ValueError("STEP mesh inventory differs from articulated joint groups")
    best = {}
    for name, cyl in obstacles.items():
        center, radius, height = cyl
        value = math.inf
        for group, (R, t) in sparse.items():
            for point in seeds[group]:
                upper = distances(R @ point + t - center, radius, height/2)
                j = int(upper.argmin())
                if upper[j] < value:
                    value = upper[j]
                    best[name] = float(value), group, int(indices[j])
    for start in range(0, len(samples), 8192):
        window = samples[start:start+8192]
        for group,(R,t) in transform_parts(window,jaw_z).items():
            for name, cyl in obstacles.items():
                center, radius, height = cyl
                incumbent, _, _ = best[name]
                ix = candidate_poses(R,t,center,radius,height/2,bounds[group],incumbent)
                if not len(ix):
                    continue
                selected = ix[representative_poses(R[ix],t[ix],center)]
                value, witness = surface_minimum(parts[group], (R[selected],t[selected]), cyl, incumbent)
                if witness is not None:
                    best[name] = value, group, start + int(selected[witness])
    clear = {}
    for name, (value, group, j) in best.items():
        _, radius, height = obstacles[name]
        slack = TOL + math.sqrt(3) * (.0002 + .001 * math.hypot(radius,height/2))
        clear[name] = dict(lower_m=value-slack, upper_m=value, part=group,
                           time_s=samples[j,0],phase=phases[j])
    garage = min(garages, key=lambda g: math.dist(samples[0,1:3], ((g[0]+g[2])/2,(g[1]+g[3])/2)))
    starts = {"initial":0}
    prepare = [i for i,p in enumerate(phases) if p == "garage_stow"]
    if prepare:
        starts["departure"] = prepare[-1]
    if phases[-1] == "garage":
        starts["returned"] = len(samples)-1
    parked = {}
    for name,j in starts.items():
        transforms = transform_parts(samples[j:j+1],jaw_z)
        parked[name] = dict(time_s=samples[j,0], **parked_envelope(parts,transforms,0,garage,display_corners))
        parked[name]["within_garage"] = bool(min(parked[name]["margins_m"].values()) >= 0)
        parked[name]["within_start_size"] = all(size <= cap for size, cap in
                                                 zip(parked[name]["size_m"], (.30, .30, .40)))
    violations = [name for name,gap in clear.items() if gap["upper_m"] < 0]
    unresolved = [name for name,gap in clear.items() if gap["lower_m"] <= 0 <= gap["upper_m"]]
    for name in ("initial", "departure", "returned"):
        if name not in parked:
            violations.append("missing_"+name)
            continue
        if not parked[name]["within_garage"]:
            violations.append(name+"_garage")
        if name in ("initial", "departure") and not parked[name]["within_start_size"]:
            violations.append(name + "_size")
    timestep = float(np.max(np.diff(samples[:, 0])))
    if timestep > .0040001 or samples[0,0] > .0040001:
        violations.append("incomplete_feedback")
    return dict(sampled_ok=not violations and not unresolved, complete_feedback="incomplete_feedback" not in violations,
                samples=len(samples), max_sample_interval_s=timestep, end_time_s=float(samples[-1,0]),
                mesh_revision=mesh_dir.name, mesh_groups=len(parts), garage_bounds_m=garage,
                parked=parked, cylinder_clearances=clear, violations=violations, unresolved=unresolved,
                scope="17 articulated STEP surfaces at measured physics ticks; finite obstacles and raw platter. Initial assembly pose stated separately. Inter-tick motion and flexible cable deformations are outside the measured samples.")
