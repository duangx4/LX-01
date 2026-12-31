"""Match a stationary 2-D scan to surveyed circular landmarks at a supplied IMU yaw."""
import math
from statistics import median
import time

import numpy as np

from .kinematics import waypoint_command


# Capture envelope and quality gates for the R2025a, 480-beam simulation.
# Real sensor range noise and correlations will require bench calibration.
MAX_CORRECTION_M = .16
RANGE_STD_M = .002
MIN_POINTS = 6


class ParkedStationCheck:
    """Arrival callback for a parked scanner, independent of wheel odometry.

    read_scan(station) supplies one bounded exposure: monotonic start time,
    ordered sensor XY returns and measured IMU yaw. The source owns deployment
    and standstill throughout the exposure. No fix is written into odometry.
    """

    def __init__(self, read_scan, sensor_pose_body, landmarks, *, clock=time.monotonic):
        self.read_scan = read_scan
        self.sensor_pose_body = sensor_pose_body
        self.landmarks = landmarks
        self.clock = clock

    def __call__(self, station, target):
        return self.measure(station, target, require_arrival=True) is not None

    def measure(self, station, prior, *, require_arrival=False):
        """Return a three-exposure pose, keeping angular samples on one branch."""
        after = self.clock()
        positions = []
        headings = []
        for _ in range(3):
            captured, points, yaw = self.read_scan(station)
            if not after < captured <= self.clock():
                raise ValueError('stale_station_scan')
            after = captured
            # The target only locates candidate arcs. Test the measured pose,
            # never the prior returned when a fit is rejected.
            fit = match_station_scan(points, (*prior[:2], yaw), self.sensor_pose_body, self.landmarks)
            if not fit['accepted']:
                raise ValueError(fit['reason'])
            if require_arrival and not waypoint_command(fit['pose'], prior)[1]:
                return None
            positions.append(fit['pose'][:2])
            headings.append(prior[2] + math.remainder(yaw - prior[2], math.tau))
        centre = tuple(float(median(axis)) for axis in zip(*positions))
        if (any(math.dist(p, centre) > .004 for p in positions)
                or max(headings) - min(headings) > .01):
            raise ValueError('inconsistent_station_scans')
        return (*centre, median(headings))


def credible_roughing_fit(frames, xy, shift):
    """Require a resolved multi-beam arc in each stationary exposure."""
    if len(frames) != 3:
        return False
    for frame in frames:
        arcs = frame["matches"]
        if len(arcs) != 1 or math.dist(frame["pose"][:2], xy) > .0015:
            return False
        arc = arcs[0]
        if (arc["landmark"] != "turntable_rim" or arc["points"] < 8
                or arc["min_information"] < .16
                or shift <= 2 * max(RANGE_STD_M, arc["rms_m"])):
            return False
    return True


def _ordered_arcs(points, predicted, radius):
    """Split contiguous returns by foreground/background gaps, including the 360° seam."""
    arcs = []
    current = []
    first_valid = last_valid = False
    for index, point in enumerate(points):
        valid = (point is not None and len(point) >= 2 and
                 all(math.isfinite(v) for v in point[:2]) and
                 math.dist(point[:2], predicted) <= radius + MAX_CORRECTION_M + .006)
        if index == 0:
            first_valid = valid
        last_valid = valid
        if current and (not valid or math.dist(point[:2], current[-1]) > .08):
            arcs.append(current)
            current = []
        if valid:
            current.append(point[:2])
    if current:
        arcs.append(current)
    if first_valid and last_valid and len(arcs) > 1 and math.dist(arcs[-1][-1], arcs[0][0]) <= .08:
        arcs[0] = arcs.pop() + arcs[0]
    return arcs


def _fit_near_arc(points, radius, *, trim_endpoints=True):
    """Fit a known radius to the visible outward-facing side of the landmark."""
    if len(points) < MIN_POINTS:
        return None
    xy = np.asarray(points, dtype=float)
    # The median bearing puts the initial centre behind the observed front face.
    midpoint = np.median(xy, axis=0)
    distance = np.linalg.norm(midpoint)
    if distance < 1e-6:
        return None
    centre = midpoint + radius * midpoint / distance
    # Each angular cell samples a footprint. Its transverse uncertainty grows
    # with range and projects most strongly onto normals near a grazing ray.
    ray_ranges = np.linalg.norm(xy, axis=1)
    if np.min(ray_ranges) < 1e-8:
        return None
    transverse = np.column_stack((-xy[:, 1], xy[:, 0])) / ray_ranges[:, None]
    bearings = np.unwrap(np.arctan2(xy[:, 1], xy[:, 0]))
    angle_step = min(float(np.median(np.abs(np.diff(bearings)))), 2 * math.pi / 480)
    angular_std_m = ray_ranges * angle_step / math.sqrt(12.)

    def projected_std(normals):
        return np.hypot(RANGE_STD_M, angular_std_m * np.sum(transverse * normals, axis=1))

    for _ in range(12):
        radial = centre - xy
        lengths = np.linalg.norm(radial, axis=1)
        if np.min(lengths) < 1e-8:
            return None
        normals = radial / lengths[:, None]
        sigma = projected_std(normals)
        delta, _, rank, _ = np.linalg.lstsq(normals / sigma[:, None], (radius - lengths) / sigma, rcond=None)
        if rank < 2:
            return None
        centre += delta
        if np.linalg.norm(delta) < 1e-7:
            break
    radial = centre - xy
    lengths = np.linalg.norm(radial, axis=1)
    if np.min(lengths) < 1e-8:
        return None
    normals = radial / lengths[:, None]
    rms = float(np.sqrt(np.mean((lengths - radius)**2)))
    # Both translation axes must be observable. Narrow arcs and clipped
    # tangencies leave the centre weakly constrained even with a small residual.
    information = normals.T @ normals / len(points)
    least_information = float(np.linalg.eigvalsh(information)[0])
    front_facing = np.sum(radial * xy, axis=1) >= -.002 * np.linalg.norm(xy, axis=1)
    # A cell straddling the silhouette combines foreground depth with the
    # centre-ray bearing. Refit once without that edge sample. A far face or
    # an invalid interior return must still fail the line-of-sight check.
    if trim_endpoints and (not front_facing[0] or not front_facing[-1]):
        first = 0 if front_facing[0] else 1
        last = len(points) if front_facing[-1] else len(points) - 1
        return _fit_near_arc(points[first:last], radius, trim_endpoints=False)
    normalized = (lengths - radius) / projected_std(normals)
    if (np.mean(normalized**2) > 1.5**2 or max(abs(normalized)) > 3. or
            least_information < .08 or not np.all(front_facing)):
        return None
    resolution_m = math.hypot(RANGE_STD_M, np.linalg.norm(centre) * math.sin(angle_step / 2.))
    return centre, rms, least_information, resolution_m


def _rotate(xy, yaw):
    x, y = xy
    c, s = math.cos(yaw), math.sin(yaw)
    return c*x - s*y, s*x + c*y


def match_station_scan(points, prior_pose, sensor_pose_body, landmarks):
    """Return a gated XY pose update for one parked snapshot, with the IMU yaw preserved.

    Points are in beam order and in the sensor's local XY plane, in metres.
    The sensor extrinsic is (body_x, body_y, yaw_about_body_z). Map entries
    contain name, center_m and radius_m. The caller validates exposure time,
    standstill and deployment, then checks independent frames for agreement.
    """
    x, y, yaw = prior_pose
    sx, sy, syaw = sensor_pose_body
    ox, oy = _rotate((sx, sy), yaw)
    sensor_world = (x + ox, y + oy)
    head_yaw = yaw + syaw
    candidates = []
    for landmark in landmarks:
        mx, my = landmark["center_m"]
        radius = landmark["radius_m"]
        predicted = _rotate((mx - sensor_world[0], my - sensor_world[1]), -head_yaw)
        for arc in _ordered_arcs(points, predicted, radius):
            fit = _fit_near_arc(arc, radius)
            if fit is None:
                continue
            measured, rms, information, resolution_m = fit
            dx, dy = _rotate((predicted[0] - measured[0], predicted[1] - measured[1]), head_yaw)
            if math.hypot(dx, dy) <= MAX_CORRECTION_M:
                candidates.append({"landmark": landmark["name"], "points": len(arc),
                                   "rms_m": rms, "min_information": information, "resolution_m": resolution_m,
                                   "delta_xy_m": [dx, dy]})
    rejected = {"accepted": False, "pose": list(prior_pose)}
    if not candidates:
        return {**rejected, "reason": "no_observable_landmark"}
    corrections = np.asarray([c["delta_xy_m"] for c in candidates])
    dx, dy = np.median(corrections, axis=0)
    if np.max(np.linalg.norm(corrections - (dx, dy), axis=1)) > .006:
        return {**rejected, "reason": "ambiguous_landmark"}
    return {"accepted": True, "reason": "matched", "pose": [x + dx, y + dy, yaw],
            "delta_xy_m": [dx, dy], "matches": candidates,
            "unresolvable_m": max(c["resolution_m"] for c in candidates)}
