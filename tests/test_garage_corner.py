"""Offline camera and map geometry checks for the parked garage correction."""
import math
import unittest
from types import SimpleNamespace
from unittest.mock import Mock

import cv2
import numpy as np

from simulation.webots.mecanum.garage_corner import axis_fixes, camera_target, edge_observations
from simulation.webots.mecanum.vision import project_down


class GarageCornerTests(unittest.TestCase):
    def setUp(self):
        self.fov = 1.3
        self.bounds = (.9, .9, 1.2, 1.2)
        self.pose = (.65, 1.0375, math.pi/2)
        ep = SimpleNamespace(arm=Mock(), body_point=lambda p:(p[1]-self.pose[1], self.pose[0]-p[0]))
        camera_target(ep,(.93,.925))
        self.joints = ep.arm.move.call_args.kwargs
        self.assertGreaterEqual(self.joints['reach'], 0.)
        self.image = np.full((480,640,3), 145, np.uint8)
        coordinates = [self.world(u,v) for u,v in ((0,0),(639,0),(0,479))]
        origin = np.array(coordinates[0])
        matrix = np.column_stack(((coordinates[1]-origin)/639,(coordinates[2]-origin)/479))
        poly = [np.linalg.solve(matrix, np.array(p)-origin) for p in ((.9,.9),(1.2,.9),(1.2,1.2),(.9,1.2))]
        blue = cv2.cvtColor(np.uint8([[[110,145,165]]]),cv2.COLOR_HSV2BGR)[0,0].tolist()
        cv2.fillConvexPoly(self.image,np.rint(poly).astype(np.int32),blue)

    def world(self,u,v):
        q = self.joints
        x,y = project_down((u,v),640,480,self.fov,q['yaw'],.06+q['reach'],.18+q['lift'],.0006)
        return np.array([self.pose[0]-y,self.pose[1]+x])

    def test_two_exposures_recover_both_axes_from_offset_prior(self):
        prior = (.671,1.0245,self.pose[2])
        edges = edge_observations(self.image,self.fov,self.joints,prior,self.bounds)
        self.assertEqual({e['axis'] for e in edges},{0,1})
        frames = [{'edges':edges}, {'edges':edges}]
        for axis, correction in axis_fixes(frames).items():
            self.assertAlmostEqual(correction+prior[axis],self.pose[axis],delta=.002)
        self.assertEqual(axis_fixes(frames[:1]),{})

    def test_tinted_floor_matches_archived_wrist_colours_and_coloured_sky_is_rejected(self):
        img = self.image.copy()
        floor = np.all(img == 145, axis=2)
        for saturation, expected in ((48, {0,1}), (100, set())):
            # The high-saturation exterior represents the similarly hued sky.
            outer_hsv = np.uint8([[[105,saturation,65]]])
            img[floor] = cv2.cvtColor(outer_hsv, cv2.COLOR_HSV2BGR)[0,0]
            edges = edge_observations(img,self.fov,self.joints,self.pose,self.bounds)
            self.assertEqual({e['axis'] for e in edges}, expected)

    def test_missing_paint_and_inconsistent_or_missing_axis_do_not_supply_fixes(self):
        self.assertEqual(edge_observations(self.image*0,self.fov,self.joints,self.pose,self.bounds),[])
        a = dict(axis=0,span_m=.15,delta_m=.02)
        self.assertEqual(axis_fixes([{'edges':[a]},{'edges':[dict(a,delta_m=.031)]}]),{})
        self.assertEqual(axis_fixes([{'edges':[a]},{'edges':[dict(a)]}]),{0:.02})
