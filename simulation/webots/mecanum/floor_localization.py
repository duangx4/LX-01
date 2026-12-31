"""Wrist-camera localization against the known colours and extents of field markings."""
import math
from statistics import median

import cv2
import numpy as np

from .vision import project_down


# Broad hue bands for the painted floor in the handling fixture. The blue
# starting squares are more saturated than the grey floor and sky backdrop.
BANDS = {
    'forbidden': ((19, 35, 30), (43, 255, 255)),
    'start': ((100, 114, 45), (119, 177, 255)),
    'staging': ((44, 40, 30), (93, 255, 255)),
    'roughing': ((3, 55, 30), (18, 255, 255)),
}


class FloorLocalization:
    """Constrain only the normal to each positively associated painted edge."""

    def __init__(self, layout):
        self.rects = {
            'forbidden': [r.bounds for r in layout.forbidden_blocks],
            'start': [r.bounds for r in layout.start_stop_zones],
            'staging': [layout.staging.bounds],
            'roughing': [layout.roughing.bounds],
        }
        self.distance_scale = 1.
        self.encoder_xy = [0., 0.]
        self.anchors = [None, None]
        self.axis_updates = [0, 0]
        self.frames = 0
        self.motion_since_frame = 0.
        self.unusable_moving_frames = 0

    def predict(self, base, raw):
        """Scale metric wheel travel by the running camera/encoder comparison."""
        delta = [raw[i] - base[i] for i in range(2)]
        self.motion_since_frame += math.hypot(*delta) + .1*abs(raw[2]-base[2])
        for axis in range(2):
            self.encoder_xy[axis] += delta[axis]
        return (*(base[i] + self.distance_scale * delta[i] for i in range(2)), raw[2])

    def observe(self, image, fov, joints, pose, *, exposure_encoder_xy=None):
        self.frames += 1
        if image is None:
            self.unavailable_frame()
            return pose
        # Downsampling suppresses single-pixel noise. Marking association
        # runs only after this independent exposure/occlusion check.
        thumbnail = cv2.resize(image, (48, 36), interpolation=cv2.INTER_AREA)
        channel_range = np.percentile(thumbnail, [5, 95], axis=(0, 1))
        if np.max(channel_range[1]-channel_range[0]) < 6:
            self.unavailable_frame()
            return pose
        self.motion_since_frame = 0.
        self.unusable_moving_frames = 0
        height, width = image.shape[:2]
        hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
        c, s = math.cos(pose[2]), math.sin(pose[2])
        evidence = [[], []]
        for colour, (low, high) in BANDS.items():
            mask = cv2.inRange(hsv, low, high)
            contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            for contour in contours:
                if cv2.contourArea(contour) < 500:
                    continue
                polygon = cv2.approxPolyDP(contour, 1.5, True).reshape(-1, 2)
                for first, second in zip(polygon, np.roll(polygon, -1, axis=0)):
                    # A clipped contour often follows the viewport border.
                    if any(abs(int(a)-int(b)) < 3 and (min(a,b) < 3 or max(a,b) > limit-4)
                           for a, b, limit in zip(first, second, (width, height))):
                        continue
                    ends = []
                    for pixel in (first, second):
                        x, y = project_down(pixel, width, height, fov, joints['yaw'],
                                            .06+joints['reach'], .18+joints['lift'], .0006)
                        ends.append((pose[0]+c*x-s*y, pose[1]+s*x+c*y))
                    self._match_edge(ends, self.rects[colour], evidence)
        corrected = list(pose)
        for axis, candidates in enumerate(evidence):
            if not candidates:
                continue
            # The longest overlapping edge supplies a hypothesis. Other
            # visible edges of the same orientation must agree within 5 mm.
            _, best = max(candidates)
            matches = [(length, error) for length, error in candidates if abs(error-best) <= .005]
            if sum(length for length, _ in matches) < .65*sum(length for length, _ in candidates):
                continue
            error = median(error for _, error in matches)
            coordinate = pose[axis]+error
            travel = self.encoder_xy if exposure_encoder_xy is None else exposure_encoder_xy
            self._update_scale(axis, coordinate, travel[axis])
            corrected[axis] += .85*error
            self.axis_updates[axis] += 1
        return tuple(corrected)

    def unavailable_frame(self):
        """Called once per due navigation observation, including missing frames."""
        if self.motion_since_frame > .0001:
            self.unusable_moving_frames += 1
        else:
            self.unusable_moving_frames = 0
        self.motion_since_frame = 0.
        if self.unusable_moving_frames >= 4:
            raise RuntimeError('navigation_camera_unavailable')

    @staticmethod
    def _match_edge(ends, rects, evidence):
        a, b = ends
        axis = int(abs(a[0]-b[0]) > abs(a[1]-b[1]))
        along = 1-axis
        span = abs(a[along]-b[along])
        if span < .065 or abs(a[axis]-b[axis]) > .0018 + .014*span:
            return
        measured = (a[axis]+b[axis])/2
        lo, hi = sorted((a[along], b[along]))
        matches = []
        for rect in rects:
            overlap = min(hi, rect[along+2])-max(lo, rect[along])
            if overlap < max(.055, .8*span):
                continue
            for target in (rect[axis], rect[axis+2]):
                if abs(target-measured) < .065:
                    matches.append((overlap, target-measured))
        if len(matches) == 1:
            evidence[axis].append(matches[0])

    def _update_scale(self, axis, observed, travel):
        anchor = self.anchors[axis]
        if anchor is None:
            self.anchors[axis] = (travel, observed)
            return
        distance = travel-anchor[0]
        if abs(distance) < .08:
            return
        measured = (observed-anchor[1])/distance
        self.anchors[axis] = (travel, observed)
        if .70 <= measured <= 1.15:
            self.distance_scale += .55*(measured-self.distance_scale)
