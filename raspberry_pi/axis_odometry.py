"""Identify longitudinal and lateral encoder scale from independent parked fixes."""
import math
from collections import deque

import numpy as np


class AxisOdometry:
    def __init__(self):
        self.basis = np.zeros((2, 2))
        self.last_fix = None
        self.intervals = deque(maxlen=8)
        self.scales = None

    def predict(self, delta, midpoint_yaw, fallback_scale, *, active):
        # Split a world displacement into the body's two translational axes.
        # The rotation used by the SE(2) integrator is its midpoint heading.
        c, s = math.cos(midpoint_yaw), math.sin(midpoint_yaw)
        forward = delta[0]*c + delta[1]*s
        lateral = -delta[0]*s + delta[1]*c
        fx, fy = c*forward, s*forward
        lx, ly = -s*lateral, c*lateral
        self.basis[0, 0] += fx
        self.basis[1, 0] += fy
        self.basis[0, 1] += lx
        self.basis[1, 1] += ly
        if not active or self.scales is None:
            return fallback_scale*delta[0], fallback_scale*delta[1]
        sf, sl = self.scales
        return fx*sf + lx*sl, fy*sf + ly*sl

    def observe(self, xy):
        # Only independent, three-frame accepted parked landmark observations
        # reach this method. No commanded destination is used as a fit target.
        xy = np.asarray(xy, dtype=float)
        if self.last_fix is not None and np.linalg.norm(xy-self.last_fix) >= .15:
            self.intervals.append((self.basis.copy(), xy-self.last_fix))
        self.last_fix = xy.copy()
        self.basis.fill(0.)
        if len(self.intervals) < 3:
            return
        design = np.vstack([a for a, _ in self.intervals])
        displacement = np.concatenate([b for _, b in self.intervals])
        scales, _, _, singular = np.linalg.lstsq(design, displacement, rcond=None)
        # Avoid learning an unexcited direction or accepting contradictory fits.
        rms = np.sqrt(np.mean((design @ scales - displacement)**2))
        if singular[-1] >= .25 and singular[0] / singular[-1] <= 8 and rms <= .030 and all(.70 <= s <= 1.20 for s in scales):
            self.scales = tuple(float(s) for s in scales)
        else:
            self.scales = None
