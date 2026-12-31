import math
import unittest
from unittest.mock import patch

import cv2
import numpy as np

from simulation.webots.mecanum.vision import _broken_dark_cap, dark_carrier_caps


class BrokenDarkRimTest(unittest.TestCase):
    radius = 16.
    centres = ((380.,155.), (259.,155.))

    def draw(self, centres, *, arc=360, include_base=True):
        grey = np.full((480,640), 75, np.uint8)
        ratio = (.015*640/(2*math.tan(.65)*self.radius))
        ratio /= ratio+.060
        for x,y in centres:
            base = (round(319.5+(x-319.5)*ratio), round(239.5+(y-239.5)*ratio))
            top = (round(x),round(y))
            if include_base:
                cv2.circle(grey,base,round(self.radius*5/3*ratio),45,-1)
            cv2.ellipse(grey,top,(16,16),0,0,arc,25,-1)
        return cv2.cvtColor(cv2.cvtColor(grey,cv2.COLOR_GRAY2BGR),cv2.COLOR_BGR2HSV)

    def run_candidates(self,image,centres, *, measured=16.):
        proposals = np.array([[(x,y,measured) for x,y in centres]],np.float32)
        with patch('cv2.HoughCircles', return_value=proposals):
            return list(_broken_dark_cap(image,self.radius))

    def test_requires_observed_motor_height_size_and_distributed_top_and_base_arcs(self):
        one=self.centres[:1]
        hits=self.run_candidates(self.draw(one),one)
        self.assertEqual(len(hits),1)
        self.assertGreaterEqual(hits[0]['observed_cap_sectors'],27)
        self.assertEqual(self.run_candidates(self.draw(one),one,measured=13),[])
        self.assertEqual(self.run_candidates(self.draw(one,arc=95),one),[])
        self.assertEqual(self.run_candidates(self.draw(one,include_base=False),one),[])

    def test_two_valid_rims_are_ambiguous(self):
        self.assertEqual(self.run_candidates(self.draw(self.centres),self.centres),[])

    def test_near_center_black_cap_on_dark_grey_carrier(self):
        image = np.full((480, 640, 3), (65, 59, 58), dtype=np.uint8)
        def find_rims():
            return [hit for hit in dark_carrier_caps(image, 45., cap_depth_m=.1834)
                    if hit['method'] == 'paired_dark_rims']
        cv2.circle(image, (305, 239), 45, (44, 44, 43), -1)
        self.assertEqual(find_rims(), [])
        cv2.circle(image, (308, 239), 59, (56, 56, 54), -1)
        cv2.circle(image, (305, 239), 45, (44, 44, 43), -1)
        found = find_rims()
        self.assertEqual(len(found), 1)
        self.assertLess(math.dist(found[0]['center_px'], (305, 239)), .5)
        cv2.circle(image, (305, 239), 45, (90, 160, 60), -1)
        self.assertEqual(find_rims(), [])
