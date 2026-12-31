import json
import math
from pathlib import Path
import unittest

from simulation.webots.mecanum.station_lidar_match import match_station_scan
from raspberry_pi.station_lidar_match import ParkedStationCheck


def scan_circles(circles, rays=480):
    points = []
    for i in range(rays):
        angle = i * 2*math.pi/rays
        c, s = math.cos(angle), math.sin(angle)
        nearest = math.inf
        for (cx, cy), radius in circles:
            along, across = cx*c + cy*s, cx*s - cy*c
            if along > 0 and abs(across) <= radius:
                distance = along - math.sqrt(radius*radius - across*across)
                if distance > 0:
                    nearest = min(nearest, distance)
        points.append((nearest*c, nearest*s, 0.) if math.isfinite(nearest) else None)
    return points


class StationLidarMatchTest(unittest.TestCase):
    def test_parked_check_rejects_reused_missing_and_disagreeing_exposures(self):
        rim = {'name': 'rim', 'center_m': (.45, 0.), 'radius_m': .15}
        points = scan_circles([((.45, 0.), .15)])
        near = scan_circles([((.4455, 0.), .15)])
        for stamps, clouds, reason in [
            ([1, 1, 3], [points]*3, 'stale_station_scan'),
            ([1, 2, 3], [points, [], points], 'no_observable_landmark'),
            ([1, 2, 3], [points, near, points], 'inconsistent_station_scans'),
        ]:
            with self.subTest(reason=reason):
                frames = iter(zip(stamps, clouds, [0.]*3))
                times = iter(range(4))
                check = ParkedStationCheck(lambda station: next(frames), (0.,)*3, [rim],
                                            clock=lambda: next(times))
                with self.assertRaisesRegex(ValueError, reason):
                    check('raw', (0.,)*3)

    def test_parked_check_requires_independent_heading(self):
        yaw = .02
        rim = {'name': 'rim', 'center_m': (.45, 0.), 'radius_m': .15}
        points = scan_circles([((.45*math.cos(yaw), -.45*math.sin(yaw)), .15)])
        times = iter(range(4))
        check = ParkedStationCheck(lambda station: (1, points, yaw), (0.,)*3, [rim],
                                    clock=lambda: next(times))
        self.assertFalse(check('raw', (0.,)*3))

    def test_deployed_extrinsics_and_heading_used_for_both_coordinates(self):
        # Body (1, 2, pi/2), sensor (0.9, 2.2, pi) and a surveyed 300 mm rim.
        rim = {"name": "rim", "center_m": [-.1, 2.2], "radius_m": .15}
        prior = (.91, 2.04, math.pi/2)
        result = match_station_scan(scan_circles([((1., 0.), .15)]), prior,
                                    (.2, .1, math.pi/2), [rim])
        self.assertTrue(result["accepted"])
        self.assertAlmostEqual(result["pose"][0], 1.)
        self.assertAlmostEqual(result["pose"][1], 2.)
        self.assertEqual(result["pose"][2], prior[2])
        self.assertGreater(result["matches"][0]["points"], 6)

    def test_missing_post_flat_wall_and_narrow_arc_reject(self):
        rim = {"name": "rim", "center_m": [1., 0.], "radius_m": .15}
        narrow = scan_circles([((1., 0.), .15)])
        narrow[4:-3] = [None] * (len(narrow)-7)
        flat = [(1., .01*i, 0.) for i in range(-16, 17)] + [None]*447
        for points in ([None]*480, scan_circles([((.88, 0.), .025)]), flat, narrow):
            with self.subTest(hits=sum(p is not None for p in points)):
                result = match_station_scan(points, (0., 0., 0.), (0., 0., 0.), [rim])
                self.assertFalse(result["accepted"])
                self.assertEqual(result["pose"], [0., 0., 0.])

    def test_ambiguous_survey_and_outside_capture_range_reject(self):
        points = scan_circles([((1., 0.), .15)])
        rim = {"name": "rim", "center_m": [1., 0.], "radius_m": .15}
        other = {"name": "second", "center_m": [1., .06], "radius_m": .15}
        result = match_station_scan(points, (0., 0., 0.), (0., 0., 0.), [rim, other])
        self.assertEqual(result["reason"], "ambiguous_landmark")
        far = match_station_scan(points, (0., .28, 0.), (0., 0., 0.), [rim])
        self.assertFalse(far["accepted"])

    def test_sparsely_sampled_real_webots_rims(self):
        source = Path(__file__).parent / "records/2026-12-05-LX01-停车圆弧拟合/scan_arcs.json"
        for row in json.loads(source.read_text(encoding="utf-8")) + json.loads(source.with_name("return_arc.json").read_text(encoding="utf-8")):
            with self.subTest(station=row["station"]):
                points = [None] * 480
                for index, xy in row["candidate_scan_points"]:
                    points[index] = xy
                rim = {"name": "rim", "center_m": [0., 1.27], "radius_m": .15}
                result = match_station_scan(points, row["before"], row["sensor"], [rim])
                self.assertTrue(result["accepted"])
                self.assertLess(math.dist(row["truth_xy"], result["pose"][:2]), result["unresolvable_m"])
