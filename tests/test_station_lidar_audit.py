import math
import unittest
from types import SimpleNamespace

from simulation.webots.arena.layout import Rect
from simulation.webots.mecanum.station_lidar_audit import (
    deployment_clearance, footprint_clearances, parked_mount_cycle, replay_stop, route_clearances, scan_schedule, score_stop,
)


def judge(t, x=0.0, state="raw_route"):
    return {"time_s": t, "base_position": [x, 0., 0.],
            "base_orientation": [1, 0, 0, 0, 1, 0, 0, 0, 1], "state": state, "batch": 1}


class StationAuditTest(unittest.TestCase):
    def setUp(self):
        square = Rect("no_entry", "test", "forbidden", (.3, .3), (.1, .1), "test", "test")
        self.layout = SimpleNamespace(half=1., forbidden_blocks=(square,), station_zones=(),
                                      obstacles=(), raw_material_center=(.7, 0.), raw_material_disc_radius=.2)

    def test_policy_requires_exact_primary_and_accepted_stops_by_batch(self):
        work = [{"batch": b, "station": s, "accepted": True} for b, s in
                [(1, "launch"), (1, "read_code_route"), (1, "raw_route"), (2, "raw_route")]]
        self.assertTrue(scan_schedule("work", 2, work)["matches"])
        self.assertFalse(scan_schedule("all", 2, work)["matches"])
        for invalid in (work[:-1], [*work, work[-1]], [*work[:-1], work[-2]],
                        [*work, dict(work[-1], accepted=False, station="return_route")]):
            self.assertFalse(scan_schedule("work", 2, invalid)["matches"])
        retry = [*work[:-1], dict(work[-1], accepted=False), dict(work[-1], target_angle_rad=math.pi/3)]
        self.assertTrue(scan_schedule("work", 2, retry)["matches"])

    def test_short_stroke_attempts_are_scored_per_station(self):
        from simulation.webots.mecanum.motion_profile import get_profile

        short = get_profile('race-short-park')['short_lidar_stations']
        sites = ('launch', 'read_code_route', 'raw_route', 'roughing_route', 'staging_route', 'return_route')
        stops = [dict(batch=1, station=site, accepted=True,
                      target_angle_rad=math.pi/3 if site in short else math.pi/2) for site in sites]
        self.assertTrue(scan_schedule('all', 1, stops, short)['matches'])
        wrong = [*stops[:3], dict(stops[3], target_angle_rad=math.pi/3), *stops[4:]]
        self.assertFalse(scan_schedule('all', 1, wrong, short)['matches'])
        fallback = [dict(stops[0], accepted=False), dict(stops[0], target_angle_rad=math.pi/2), *stops[1:]]
        self.assertTrue(scan_schedule('all', 1, fallback, short)['matches'])
        meta = dict(frame_times_s=[.096, .192, .288], time_s=.288, before_pose=[0.]*3, after_pose=[0.]*3)
        second = dict(fallback[1], **meta)
        self.assertFalse(score_stop(second, {}, {}, {}, .096, short_stations=short)['checks']['retry_follows_rejected_group'])
        first = dict(fallback[0], **dict(meta, frame_times_s=[0.,.032,.064], time_s=.064))
        self.assertTrue(score_stop(second, {}, {}, {}, .096, first, short)['checks']['retry_follows_rejected_group'])

    def test_contiguous_wheel_credit_and_independent_deployment_replay(self):
        from simulation.webots.mecanum.station_lidar import StationLidar

        station = StationLidar.__new__(StationLidar)
        station.wheel_sample, station.still_frames = None, 0
        for tick in range(5):
            station.track_still_wheels(.032*tick, [0.]*4, [0.]*3)
        self.assertEqual(station.still_frames, 4)
        for stamp, angles, command in ((.16, [0.,0.,0.,.002], [0.]*3),
                                       (.192, [0.,0.,0.,.002], [.01,0.,0.]),
                                       (.256, [0.,0.,0.,.002], [0.]*3)):
            station.track_still_wheels(stamp, angles, command)
            self.assertEqual(station.still_frames, 0)
        angle = math.pi/3
        stop = dict(target_angle_rad=angle, time_s=.96, frame_times_s=[.768,.864,.96],
                    mount_cycle=dict(start_s=.128, wheels_still_s=.384, stowed_s=1.28, stowed_angle_rad=0.,
                                     angles=[dict(target_rad=angle, issued_s=.384, at_angle_s=.672)]))
        fields = dict.fromkeys(('cmd_vx','cmd_vy','cmd_wz'), 0.)
        fields.update({f'measured_{w}_rad_s':0. for w in ('fl','fr','rl','rr')})
        wheels = {round(.032*i,7): fields.copy() for i in range(1,41)}
        self.assertTrue(parked_mount_cycle(stop,wheels))
        for stamp, column in ((.032, 'measured_rr_rad_s'), (1.216, 'cmd_wz')):
            wheels[stamp][column] = .08
            self.assertFalse(parked_mount_cycle(stop,wheels))
            wheels[stamp][column] = 0.
        del wheels[.064]
        self.assertFalse(parked_mount_cycle(stop,wheels))

    def test_central_handoff_replays_swept_continuation_and_rejects_blocked_edge(self):
        from simulation.webots.arena.model import load_config
        from simulation.webots.mecanum.motion_profile import get_profile
        from simulation.webots.mecanum.scene import fixture_layout, load_robot
        from simulation.webots.mecanum.station_lidar_audit import central_handoffs

        layout, _ = fixture_layout(load_config())
        params = load_robot()['params']
        profile = get_profile('race-pass')
        yaw = math.pi/2
        pose = [-.029, 0., yaw]
        goal = [0., .89, yaw]
        leg = {'target':[0., 0., yaw], 'actual':pose, 'arrived':False, 'continued_to':goal}
        following = {'target':goal, 'plan':{'path':[pose,goal]}}
        routes = [{'legs':[leg,following]}]
        self.assertTrue(central_handoffs(routes,layout,params,profile))
        for blocked in ([.45,.45,yaw], [.02,.90,yaw]):
            following['target'] = blocked
            if blocked[0] == .45:
                leg['continued_to'] = blocked
            else:
                leg['continued_to'] = goal
            self.assertFalse(central_handoffs(routes,layout,params,profile))

    def test_seven_stop_schedules_keep_launch_qr_raw_and_return(self):
        for policy, kept_route in (("all-no-rough", "staging_route"), ("all-no-staging", "roughing_route"),
                                   ("same-path-no-rough", "staging_route"), ("same-path-no-staging", "roughing_route")):
            with self.subTest(policy=policy):
                visits = [(1, "launch"), (1, "read_code_route"), (1, "raw_route"), (1, kept_route),
                          (2, "raw_route"), (2, kept_route), (2, "return_route")]
                stops = [{"batch": batch, "station": station, "accepted": True} for batch, station in visits]
                self.assertTrue(scan_schedule(policy, 2, stops)["matches"])
                for other in ("all", "work"):
                    self.assertFalse(scan_schedule(other, 2, stops)["matches"])

    def test_same_path_options_preserve_leg_targets_and_wait_for_wheels_without_fix(self):
        from simulation.webots.mecanum.station_lidar import StationLidar

        target, tolerance = (.9, -.9, 1.3), {"position_tolerance": .0005}
        for policy, state in (("same-path-no-rough", "roughing_route"), ("same-path-no-staging", "staging_route")):
            def execute(choice):
                station = StationLidar.__new__(StationLidar)
                episode = SimpleNamespace(state=state, motion={}, odo=SimpleNamespace(pose=(1., 0., 0.)), routes=[],
                                          rig=SimpleNamespace(s=SimpleNamespace(getTime=lambda: 3.)))
                station.episode = episode
                station.policy = choice
                station.landmarks = [{"center_m": (.8, -.6)}]
                steps = []
                station.drive = lambda dest, tol, record: steps.append(("drive", dest, tol))
                station.fix = lambda site: steps.append(("fix", site))
                station.settle = lambda: steps.append(("settle",))
                station.navigate(target, tolerance)
                return steps, episode.routes[0]
            with self.subTest(policy=policy):
                reference, _ = execute("all")
                steps, record = execute(policy)
                self.assertEqual(steps, [("settle",) if s[0] == "fix" else s for s in reference])
                self.assertEqual(record["settled_without_scan_s"], 3.)
                self.assertEqual(record["start"], record["actual"])

    def test_staging_transit_rejects_blocked_edge_before_motion(self):
        from unittest.mock import Mock, patch
        from simulation.webots.mecanum.station_lidar import StationLidar, STAGING_TRANSIT
        station = StationLidar.__new__(StationLidar)
        station.sensor = Mock()
        station.sensor.getValue.return_value = 0.
        episode = station.episode = Mock()
        episode.motion = {"linear_m_s": .4, "yaw_rad_s": .5, "position_gain_s_inv": 5.}
        episode.odo.pose = (0., -.87, -math.pi/2)
        with patch("simulation.webots.mecanum.planner.Planner") as make_planner:
            planner = make_planner.return_value
            planner.edge_allowed.side_effect = [True, False]
            self.assertFalse(station.cross_to_staging((-.80, 0., 1.01), {}))
            episode.send_motion.assert_not_called()
            self.assertEqual(planner.edge_allowed.call_args.args, STAGING_TRANSIT[:2])

    def test_return_scan_precedes_narrow_corridor_and_retains_final_parking(self):
        from simulation.webots.arena.model import load_config
        from simulation.webots.mecanum.motion_profile import get_profile
        from simulation.webots.mecanum.scene import fixture_layout
        from simulation.webots.mecanum.station_lidar import StationLidar

        profile = get_profile("station-return")
        station = StationLidar.__new__(StationLidar)
        station.episode = SimpleNamespace(state="return_route", motion=profile, routes=[],
                                          odo=SimpleNamespace(pose=(-.87, 0., math.pi)))
        station.policy = "all"
        station.landmarks = [{"center_m": (0., 1.27)}]
        steps = []
        station.drive = lambda dest, tol, rec: steps.append(("drive", dest, tol))
        station.fix = lambda site: steps.append(("fix", site))
        goal = (1.043, 1.043, math.pi)
        tolerance = {"position_tolerance": .0005, "yaw_tolerance": .001}
        station.navigate(goal, tolerance)
        scan, fix, entry, park = steps
        self.assertEqual(fix, ("fix", "return_route"))
        self.assertEqual(park, ("drive", goal, tolerance))
        layout, obstacles = fixture_layout(load_config())
        gate_y = (layout.half + obstacles[0].y + obstacles[0].radius_m) / 2
        self.assertAlmostEqual(entry[1][1], gate_y)
        # Include the lateral error that caused the pre-scan field guard,
        # and a simultaneous longitudinal error and normal transit yaw error.
        x, y, yaw = scan[1]
        for dx in (-.03, .03):
            for dy in (-.03, .03):
                for angle in (-.01, .01):
                    pose = (x+dx, y+dy, yaw+angle)
                    self.assertTrue(layout.check_robot_pose(*pose, length=.31, width=.29)["allowed"])
                    self.assertGreater(deployment_clearance(pose, layout)["conservative_gap_m"], .03)

    def test_west_facing_scan_checks_mirrored_crossing_before_motion(self):
        from unittest.mock import Mock, patch
        from simulation.webots.mecanum.station_lidar import StationLidar, STAGING_TRANSIT
        station = StationLidar.__new__(StationLidar)
        station.sensor = Mock()
        station.sensor.getValue.return_value = 0.
        episode = station.episode = Mock()
        episode.motion = {"linear_m_s": .4, "yaw_rad_s": .5}
        episode.odo.pose = (0., -.87, -math.pi/2)
        with patch("simulation.webots.mecanum.planner.Planner") as factory:
            edge = factory.return_value.edge_allowed
            edge.side_effect = [True, False]
            self.assertFalse(station.cross_to_staging((-.76, 0., 2.32), {}))
            a, b = edge.call_args.args
            for mirrored, (x, y, yaw) in zip((a, b), STAGING_TRANSIT):
                self.assertEqual(mirrored, (x, y, -math.pi-yaw))
            episode.send_motion.assert_not_called()

    def test_oblique_scan_adjusts_only_observation_and_keeps_final_pose(self):
        from unittest.mock import Mock
        from simulation.webots.mecanum.motion_profile import get_profile
        from simulation.webots.mecanum.station_lidar import StationLidar
        stage = StationLidar.__new__(StationLidar)
        goal = (-.87, 0., math.pi)
        stage.episode = SimpleNamespace(state="staging_route", motion=get_profile("station-angle"),
                                        routes=[], odo=SimpleNamespace(pose=(0., 0., 0.)))
        stage.policy = "all"
        stage.landmarks = [{"center_m": (0., 1.27)}]
        stage.drive, stage.fix = Mock(), Mock()
        stage.navigate(goal, {})
        x, y, heading = stage.drive.call_args_list[-2].args[0]
        self.assertAlmostEqual(x, -.76)
        self.assertEqual(y, 0.)
        self.assertAlmostEqual(heading, math.atan2(1.27, .76) + math.radians(75))
        stage.fix.assert_called_once_with("staging_route")
        self.assertEqual(stage.drive.call_args.args[0], goal)

    def test_envelope_to_corner_field_and_circle(self):
        gaps = footprint_clearances((0., 0., 0.), self.layout, .2, .4)
        self.assertAlmostEqual(gaps["field_edge"], .8)
        self.assertAlmostEqual(gaps["no_entry"], math.hypot(.15, .05))
        self.assertAlmostEqual(gaps["turntable"], .4)
        rotated = footprint_clearances((0., 0., math.pi / 2), self.layout, .2, .4)
        self.assertAlmostEqual(rotated["turntable"], .3)
        self.assertEqual(footprint_clearances((.3, .3, .42), self.layout, .2, .4)["no_entry"], 0.)

    def test_folded_and_swept_mount_can_be_the_limiting_envelope(self):
        layout = SimpleNamespace(half=1., forbidden_blocks=(), station_zones=(), obstacles=(),
                                 raw_material_center=(3., 3.), raw_material_disc_radius=.1)
        result, = route_clearances([judge(1., .8)], layout, {"length_m": .28, "width_m": .26})
        self.assertAlmostEqual(result["minimum_m"], .059)
        self.assertAlmostEqual(result["folded_minimum_m"], .0535)
        sweep = deployment_clearance((.8, 0., 0.), layout)
        self.assertEqual(sweep["closest"], "field_edge")
        self.assertLess(sweep["conservative_gap_m"], 0.)

    def test_fallback_stays_parked_between_rejected_and_accepted_groups(self):
        first = {"station": "launch", "batch": 1, "accepted": False,
                 "frame_times_s": [.096, .192, .288], "time_s": .288}
        later = {**first, "target_angle_rad": math.pi/3, "accepted": True, "reason": "within_resolution",
                 "frame_times_s": [.576, .672, .768], "time_s": .768,
                 "before_pose": [0., 0., 0.], "after_pose": [0., 0., 0.]}
        truth = {round(i*.032, 3): judge(i*.032) for i in range(3, 25)}
        zero = {"cmd_vx": 0., "cmd_vy": 0., "cmd_wz": 0.,
                **{f"measured_{w}_rad_s": 0. for w in ("fl", "fr", "rl", "rr")}}
        wheels = {t: zero.copy() for t in truth}
        scans = {("launch", t): {} for t in later["frame_times_s"]}
        decision = score_stop(later, scans, truth, wheels, .096, first)
        self.assertTrue(all(decision["checks"].values()))
        between = .416
        wheels[between]["cmd_vx"] = .02
        self.assertFalse(score_stop(later, scans, truth, wheels, .096, first)["checks"]["parked_during_observation"])
        self.assertFalse(score_stop(later, scans, truth, wheels, .096)["checks"]["retry_follows_rejected_group"])
        first["accepted"] = True
        self.assertFalse(score_stop(later, scans, truth, wheels, .096, first)["checks"]["retry_follows_rejected_group"])

    def test_replay_uses_the_encoder_angle_of_each_group(self):
        from simulation.webots.mecanum.lidar_mount import extrinsics
        from simulation.webots.mecanum.station_lidar_match import match_station_scan
        self.layout.raw_material_center = (1.35, 0.)
        spec = {"horizontal_resolution": 480}
        for target in (math.pi/2, math.pi/3):
            sx, sy, _, yaw = extrinsics(target)
            pose = [0., 0., 0.]
            landmark = {"name": "turntable_rim", "center_m": self.layout.raw_material_center,
                        "radius_m": self.layout.raw_material_disc_radius}
            dx = landmark["center_m"][0] - sx
            dy = landmark["center_m"][1] - sy
            cloud = []
            for beam in range(480):
                bearing = beam * 2*math.pi / 480
                projection = dx*math.cos(bearing+yaw) + dy*math.sin(bearing+yaw)
                disc = projection**2 - dx**2 - dy**2 + landmark["radius_m"]**2
                if projection > 0 and disc > 0:
                    r = projection - math.sqrt(disc)
                    cloud.append([r*math.cos(bearing), r*math.sin(bearing)])
                else:
                    cloud.append(None)
            fit = match_station_scan(cloud, pose, (sx, sy, yaw), [landmark])
            self.assertTrue(fit["accepted"])
            times = [.096, .192, .288]
            stop = {"station": "launch", "accepted": True, "reason": "within_resolution", "time_s": .288,
                    "frame_times_s": times, "before_pose": pose, "after_pose": pose}
            if target != math.pi/2:  # Old 90-degree archives omitted this field.
                stop["target_angle_rad"] = target
            scans = {("launch", t): {"points_xy": cloud, "angle_rad": target, "matches": fit,
                                     "sensor_pose_body": (sx,sy,yaw), "before_pose": pose} for t in times}
            self.assertTrue(replay_stop(stop, scans, self.layout, spec))
            # Only the roughing profile may apply a credible sub-beam shift.
            offset = [.006, 0., 0.]
            rough_fit = match_station_scan(cloud, offset, (sx, sy, yaw), [landmark])
            if rough_fit["unresolvable_m"] < .006:
                offset[0] = .9 * rough_fit["unresolvable_m"]
                rough_fit = match_station_scan(cloud, offset, (sx, sy, yaw), [landmark])
            rough_stop = dict(stop, station="roughing_route", before_pose=offset,
                              after_pose=rough_fit["pose"], reason="roughing_arc_fit")
            rough_scans = {("roughing_route", t): dict(scans[("launch", t)], before_pose=offset,
                                                       matches=rough_fit) for t in times}
            self.assertTrue(replay_stop(rough_stop, rough_scans, self.layout, spec, roughing_arc_fit=True))
            self.assertFalse(replay_stop(rough_stop, rough_scans, self.layout, spec))
            rough_stop["after_pose"] = [*rough_fit["pose"][:2], .01]
            self.assertFalse(replay_stop(rough_stop, rough_scans, self.layout, spec, roughing_arc_fit=True))

            scans[("launch", times[1])]["angle_rad"] = target - .01
            self.assertFalse(replay_stop(stop, scans, self.layout, spec))
            stop["target_angle_rad"] = math.pi/4
            self.assertFalse(replay_stop(stop, scans, self.layout, spec))

    def test_sub_beam_fit_rejects_poor_or_inconsistent_returns(self):
        from simulation.webots.mecanum.station_lidar_match import credible_roughing_fit
        arc = {"landmark": "turntable_rim", "points": 10, "min_information": .23, "rms_m": .003}
        frame = {"matches": [arc], "pose": [.01, 0., 0.]}
        self.assertTrue(credible_roughing_fit([frame]*3, [.01, 0.], .01))
        for bad in ({"points": 7}, {"min_information": .12}, {"rms_m": .006}):
            mixed = [frame, frame, dict(frame, matches=[dict(arc, **bad)])]
            self.assertFalse(credible_roughing_fit(mixed, [.01, 0.], .01))
        self.assertFalse(credible_roughing_fit([frame, frame, dict(frame, pose=[.012, 0., 0.])], [.01, 0.], .01))

    def test_motion_between_lidar_frames_and_false_fix_are_visible(self):
        times = [.096, .192, .288]
        stop = {"frame_times_s": times, "time_s": .288, "station": "launch",
                "before_pose": [.04, 0., 0.], "after_pose": [0., 0., 0.], "accepted": True}
        truth = {t: judge(t) for t in [.096, .128, .16, .192, .224, .256, .288]}
        zero = {"cmd_vx": 0., "cmd_vy": 0., "cmd_wz": 0.,
                **{f"measured_{w}_rad_s": 0. for w in ("fl", "fr", "rl", "rr")}}
        wheels = {t: zero.copy() for t in truth}
        scans = {("launch", t): {"time_s": t} for t in times}
        ok = score_stop(stop, scans, truth, wheels, .096)
        self.assertTrue(all(ok["checks"].values()))
        self.assertEqual(ok["error_before_m"], .04)
        self.assertEqual(ok["error_after_m"], 0.)
        wheels[.16]["measured_fl_rad_s"] = .4
        stop["after_pose"] = [.12, 0., 0.]
        bad = score_stop(stop, scans, truth, wheels, .096)
        self.assertFalse(bad["checks"]["parked_during_observation"])
        self.assertTrue(bad["regressed_over_3mm"])
        stop["frame_times_s"] = [.096, .096, .192]
        self.assertFalse(score_stop(stop, scans, truth, wheels, .096)["checks"]["distinct_new_frames"])


if __name__ == "__main__":
    unittest.main()
