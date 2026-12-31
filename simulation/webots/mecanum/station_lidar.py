"""Station-only STL-19P positioning for the competition handling fixture."""
import json
import math
from statistics import median

from .axis_odometry import AxisOdometry
from .lidar_model import simulated_scan, scan_options
from .perception import decode_scan
from .lidar_mount import DEFAULT_DEPLOY_RAD, extrinsics
from .station_lidar_match import credible_roughing_fit, match_station_scan
from .station_policy import KEEP_OBSERVATION_WAYPOINTS, SKIPPED_STOPS


# Enter the central crossing from the south and leave to the west. The
# expanded rectangle can turn diagonally inside the crossing, but not
# throughout the narrow aisles. Distances refer to the known fixture map.
STAGING_TRANSIT = ((0., -.22, -math.pi/2), (0., 0., -math.pi/4),
                   (-.22, 0., 0.), (-.68, 0., 0.))


class StationLidar:
    def __init__(self, episode):
        self.episode = episode
        rig = episode.rig
        self.policy = rig.scene["handling"].get("station_policy", "all")
        self.motor = rig.s.getDevice("lidar_deploy_motor")
        mount_p = rig.scene["handling"].get("motion_profile", {}).get("mount_position_p")
        if mount_p is not None:
            self.motor.setControlPID(mount_p, 0., 0.)
        self.sensor = rig.s.getDevice("lidar_deploy_sensor")
        self.sensor.enable(32)
        self.lidar = rig.s.getDevice("navigation_lidar")
        self.spec = rig.scene["navigation_lidar"]
        self.period_ms = self.spec["sample_period_ms"]
        self.landmarks = [{"name": "turntable_rim", "center_m": list(rig.layout.raw_material_center),
                           "radius_m": rig.layout.raw_material_disc_radius}]
        self.stops = []
        self.wheel_sample = None
        self.still_frames = 0
        self.scale = 1.
        self.raw_xy = [0., 0.]
        self.axis_approach = False
        self.axis = AxisOdometry() if episode.motion.get("axis_odometry") else None
        self.anchor = None
        self.trace = rig.run_dir / "station_scans.jsonl"

    def predict(self, before, after, imu_yaw=None):
        delta = [after[i] - before[i] for i in range(2)]
        for i in range(2):
            self.raw_xy[i] += delta[i]
        if self.axis is not None:
            midpoint = imu_yaw + .5 * math.remainder(after[2] - imu_yaw, math.tau)
            dx, dy = self.axis.predict(delta, midpoint, self.scale, active=self.axis_approach)
            return before[0]+dx, before[1]+dy, after[2]
        return (before[0]+self.scale*delta[0], before[1]+self.scale*delta[1], after[2])

    def set_mount(self, angle):
        self.motor.setPosition(angle)
        stable = 0
        for _ in range(100):
            self.episode.tick()
            measured = self.sensor.getValue()
            stable = stable + 1 if abs(measured-angle) <= .003 else 0
            if stable >= 3:
                return
        raise RuntimeError("station_mount_timeout")

    def track_still_wheels(self, now, angles, command):
        previous = self.wheel_sample
        still = (previous is not None and abs(now-previous[0]-.032) < 1e-6
                 and not any(command) and len(angles) == len(previous[1]) == 4
                 and all(abs(a-b) <= .001 for a, b in zip(angles, previous[1])))
        self.still_frames = min(12, self.still_frames + 1) if still else 0
        self.wheel_sample = (now, tuple(angles))

    def settle(self):
        e = self.episode
        previous = [s.getValue() for s in e.rig.sensors]
        now = e.rig.s.getTime()
        credited = 0
        if (e.motion.get("reuse_parked_encoders") and not any(e.rig.last_command)
                and self.wheel_sample == (now, tuple(previous))):
            credited = self.still_frames
        e.send_stop()
        if credited == 12:
            return credited
        steady = credited
        for _ in range(64):
            e.tick()
            current = [s.getValue() for s in e.rig.sensors]
            steady = steady + 1 if max(abs(a-b) for a,b in zip(current,previous)) <= .001 else 0
            previous = current
            if steady >= 12:
                return credited
        raise RuntimeError("station_wheels_not_settled")

    def fix(self, station):
        e = self.episode
        start_s = e.rig.s.getTime()
        credited = self.settle()
        settled_s = e.rig.s.getTime()
        cycle = {"start_s": start_s, "wheels_still_s": settled_s, "angles": []}
        try:
            angles = (DEFAULT_DEPLOY_RAD, math.pi/3)
            if station in e.motion.get("short_lidar_stations", ()):
                angles = tuple(reversed(angles))
            if e.motion.get("reuse_parked_encoders"):
                cycle["credited_wheel_intervals"] = credited
            for angle in angles:
                issued_s = e.rig.s.getTime()
                self.set_mount(angle)
                at_angle_s = e.rig.s.getTime()
                accepted = self.observe_parked(station, angle)
                cycle["angles"].append({"target_rad": angle, "issued_s": issued_s,
                                        "at_angle_s": at_angle_s, "decision_s": e.rig.s.getTime()})
                self.stops[-1]["mount_cycle"] = cycle
                if accepted:
                    return
            raise RuntimeError("station_lidar_"+self.stops[-1]["reason"])
        finally:
            cycle["stow_issued_s"] = e.rig.s.getTime()
            self.set_mount(0.)
            cycle["stowed_s"] = e.rig.s.getTime()
            cycle["stowed_angle_rad"] = self.sensor.getValue()

    def observe_parked(self, station, target_angle):
        e = self.episode
        row = {"station":station, "batch":e.batch, "frame_times_s":[], "accepted":False,
               "target_angle_rad":target_angle}
        poses = []
        fits = []
        resolution = []
        try:
            self.lidar.enable(self.period_ms)
            self.lidar.enablePointCloud()
            for _ in range(3):
                for _ in range(self.period_ms // 32):
                    e.tick()
                now = e.rig.s.getTime()
                angle = self.sensor.getValue()
                if abs(angle-target_angle) > .003:
                    raise RuntimeError("station_mount_unsettled")
                sx, sy, _, yaw = extrinsics(angle)
                cloud, ranges = simulated_scan(self.lidar,self.spec)
                points = decode_scan(cloud,ranges,**scan_options(self.spec))
                points_xy = [list(p[:2]) if math.isfinite(p[0]) else None for p in points]
                prior = tuple(e.odo.pose)
                match = match_station_scan(points_xy,prior,(sx,sy,yaw),self.landmarks)
                frame = {"station":station, "time_s":now, "sensor_pose_body":[sx,sy,yaw],
                         "angle_rad":angle, "before_pose":prior, "points_xy":points_xy,
                         "matches":match}
                with self.trace.open("a",encoding="utf-8") as out:
                    out.write(json.dumps(frame,allow_nan=False)+"\n")
                row["frame_times_s"].append(now)
                if match["accepted"]:
                    fits.append(match)
                    poses.append(match["pose"])
                    resolution.append(match["unresolvable_m"])
                else:
                    row["reason"] = match["reason"]
            row.update(time_s=e.rig.s.getTime(), before_pose=list(e.odo.pose), after_pose=list(e.odo.pose))
            if len(poses) == 3:
                xy = tuple(median(p[i] for p in poses) for i in range(2))
                if max(math.dist(xy,p[:2]) for p in poses) <= .004:
                    row["resolution_m"] = median(resolution)
                    shift = math.dist(xy, e.odo.pose[:2])
                    if shift <= row["resolution_m"]:
                        if (station == "roughing_route" and e.motion.get("roughing_arc_fit")
                                and credible_roughing_fit(fits, xy, shift)):
                            e.odo.pose = (*xy, e.odo.pose[2])
                            row.update(accepted=True, reason="roughing_arc_fit", after_pose=list(e.odo.pose))
                            # Start a fresh scale interval at the next normal fix.
                            self.anchor = None
                        else:
                            row.update(accepted=True,reason="within_resolution")
                            if self.anchor is None:
                                self.learn_scale(e.odo.pose[:2])
                    else:
                        e.odo.pose = (*xy,e.odo.pose[2])
                        row.update(accepted=True,reason="three_agree",after_pose=list(e.odo.pose))
                        self.learn_scale(xy)
                else:
                    row["reason"] = "inconsistent_scans"
            if self.axis is not None and row["accepted"]:
                self.axis.observe(xy)
                row["body_axis_scales"] = self.axis.scales
            row["wheel_distance_scale"] = self.scale
            self.stops.append(row)
        finally:
            self.lidar.disablePointCloud()
            self.lidar.disable()
        return row["accepted"]

    def learn_scale(self, xy):
        # Fit one common shaft-distance scale from independent stationary fixes.
        # Unobserved turns, the plant slip factors and judge truth are not inputs.
        if self.anchor:
            start_raw, start_xy = self.anchor
            raw = [a-b for a,b in zip(self.raw_xy,start_raw)]
            observed = [a-b for a,b in zip(xy,start_xy)]
            norm2 = sum(v*v for v in raw)
            if norm2 < .15**2:
                return
            measured = sum(a*b for a,b in zip(observed,raw)) / norm2
            if .70 <= measured <= 1.20:
                self.scale = measured
        self.anchor = (tuple(self.raw_xy),tuple(xy))

    def navigate(self, target, tolerance):
        e = self.episode
        x, y, yaw = target
        if e.state == "read_code_route":
            y += e.motion.get("code_scan_y_offset_m", 0.)
        if e.state == "raw_route":
            y -= .12  # scan before entering the working reach of the turntable
        if e.state == "staging_route":
            x += e.motion.get("staging_setback_m", .07)
        tx, ty = self.landmarks[0]["center_m"]
        look = math.atan2(ty-y,tx-x)
        if e.state == "staging_route" and e.motion.get("staging_scan_bias_deg"):
            # Face closer to the subsequent stacking pose. The lidar must
            # still see the rim and pass the normal three-frame stationary fix.
            delta = math.remainder(yaw - look, math.tau)
            bias = math.radians(e.motion["staging_scan_bias_deg"])
            look += math.copysign(min(bias, abs(delta)), delta)
        corridor_entry = None
        if e.state == "return_route":
            approach = e.motion.get("return_approach_xy_m")
            if approach:
                (x, y), corridor_entry = approach
            else:
                x -= .12
            look = yaw
        record = {"start":e.odo.pose,"target":target,"arrived":False,"legs":[]}
        e.routes.append(record)
        scan_here = e.state not in SKIPPED_STOPS[self.policy]
        next_stop = (x,y,look) if scan_here or self.policy in KEEP_OBSERVATION_WAYPOINTS else target
        continuation = next_stop if e.motion.get("central_handoff") else None
        if e.state == "return_route" and e.motion.get("central_return_route"):
            turn = (0., .89, math.pi/2)
            self.drive((0., 0., math.pi/2), {}, record, continue_to=turn if continuation else None)
            self.drive(turn, {}, record, continue_to=continuation)
        if e.state == "raw_route" and e.batch == 2 and e.motion.get("central_raw_route"):
            # Depart staging along the open west lane, then take the central
            # northbound lane. Each leg is planned and swept from current odometry.
            self.drive((0., 0., yaw), {}, record, continue_to=continuation)
        if e.state == "staging_route":
            early_turn = scan_here and e.motion.get("turn_at_crossing", False)
            if not early_turn or not self.cross_to_staging((x, y, look), record):
                self.drive((0.,0.,-math.pi/2),{},record)
        if scan_here or self.policy in KEEP_OBSERVATION_WAYPOINTS:
            self.axis_approach = scan_here and (e.state == "return_route" or (e.state == "raw_route" and e.batch == 2))
            self.drive((x,y,look),{},record)
            if scan_here:
                self.fix(e.state)
                self.axis_approach = False
            else:
                self.settle()
                record["settled_without_scan_s"] = e.rig.s.getTime()
            if corridor_entry is not None:
                west_view = e.motion.get("west_garage_view_xy_m")
                if west_view and scan_here and e.motion.get("garage_camera"):
                    from .garage_corner import observe_garage
                    self.drive((*west_view, yaw), {}, record)
                    observe_garage(e, record, "west")
                self.drive((*corridor_entry, yaw), {}, record)
        if scan_here and e.state == "return_route" and e.motion.get("garage_camera"):
            from .garage_corner import observe_garage
            if not e.motion.get("west_garage_view_xy_m"):
                observe_garage(e,record,"west")
            self.drive((.94,1.035,yaw),{},record)
            observe_garage(e,record,"entrance")
        self.drive(target,tolerance,record)
        record.update(actual=e.odo.pose,arrived=True)

    def cross_to_staging(self, scan_pose, record):
        from .core import waypoint_command
        from .planner import Planner

        e = self.episode
        if abs(self.sensor.getValue()) > .003:
            raise RuntimeError("station_lidar_not_stowed")
        planner = Planner(e.rig.layout, e.rig.p, linear_limit=e.motion["linear_m_s"],
                          yaw_limit=e.motion["yaw_rad_s"])
        crossing = STAGING_TRANSIT
        if math.cos(scan_pose[2]) < 0:
            # Both axial headings fit the west aisle. Choose the west-facing
            # heading when it requires less rotation at the scan site.
            crossing = tuple((x, y, -math.pi-yaw) for x, y, yaw in crossing)
        if e.motion.get("rough_work_yaw_rad") is not None and math.sin(e.odo.pose[2]) > 0:
            # A north-facing chassis leaves roughing already aligned with the south aisle.
            crossing = tuple((x, y, -yaw) for x, y, yaw in crossing)
        if e.motion.get("sideways_crossing"):
            # The base is already north-facing. Only the direction of translation
            # changes at the intersection. Recheck both swept legs before use.
            crossing = ((0., 0., scan_pose[2]),)
        path = (tuple(e.odo.pose), *crossing, scan_pose)
        if not all(planner.edge_allowed(a, b) for a, b in zip(path, path[1:])):
            return False
        switches = []
        record["transit"] = {"path": path, "switches": switches}
        for waypoint, following in zip(crossing, path[2:]):
            for _ in range(1400):
                pose = tuple(e.odo.pose)
                # Switch before settling only when the outgoing edge is
                # verified from the actual encoder/IMU estimate at this tick.
                yaw_error = abs(math.remainder(waypoint[2] - pose[2], 2*math.pi))
                if (math.dist(pose[:2], waypoint[:2]) <= .025 and yaw_error <= .08
                        and planner.edge_allowed(pose, following)):
                    switches.append({"time_s": e.rig.s.getTime(), "pose": pose})
                    break
                cmd, reached = waypoint_command(pose, waypoint, linear_limit=planner.linear_limit,
                                                yaw_limit=planner.yaw_limit,
                                                gain=e.motion["position_gain_s_inv"])
                if reached:
                    raise RuntimeError("staging_transit_edge_blocked")
                e.send_motion(cmd)
                e.tick()
            else:
                raise RuntimeError("staging_transit_timeout")
        return True

    def drive(self, target, tolerance, record, *, continue_to=None):
        if abs(self.sensor.getValue()) > .003:
            raise RuntimeError("station_lidar_not_stowed")
        leg = {"target": target}
        record["legs"].append(leg)
        self.episode.drive_leg(target,tolerance,leg,continue_to=continue_to)
