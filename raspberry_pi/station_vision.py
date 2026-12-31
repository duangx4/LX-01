"""Numbered work marks in a rectified, downward-looking camera."""
from dataclasses import dataclass
import math

import cv2
import numpy as np

from .vision import detect_blocks


@dataclass(frozen=True)
class GroundCamera:
    principal_px: tuple[float, float]
    origin_m: tuple[float, float]  # Body (forward, left) below the optical axis.
    mm_per_px: float

    def project(self, centre):
        u, v = self.principal_px
        f, left = self.origin_m
        return (f + (v-centre[1])*self.mm_per_px/1000,
                left + (u-centre[0])*self.mm_per_px/1000)


@dataclass(frozen=True)
class Mark:
    number: int
    centre_px: tuple[float, float]
    single_px: tuple[float, float]
    coverage: float
    rms_mm: float


_ANGLES = np.linspace(0., math.tau, 180, endpoint=False)
_RAYS = np.column_stack((np.cos(_ANGLES), np.sin(_ANGLES)))
_RADII = np.array([53., 58., 65., 75., 85., 95.])/2 - .75


def _seed(ink, scale):
    contours, _ = cv2.findContours(ink, cv2.RETR_LIST, cv2.CHAIN_APPROX_NONE)
    seeds = []
    for contour in contours:
        if len(contour) < 5 or not 24 < math.sqrt(cv2.contourArea(contour)/math.pi)*scale < 50:
            continue
        centre, axes, _ = cv2.fitEllipse(contour)
        if min(axes) > 0 and max(axes) / min(axes) < 1.04:
            seeds.append((max(axes), centre))
    if not seeds:
        raise ValueError('ring_geometry')
    _, centre = max(seeds)
    if any(math.dist(other, centre)*scale > 2 for _, other in seeds):
        raise ValueError('ambiguous_marks')
    return centre


def _fit(contrast, centre, scale, radii_mm, rays=_RAYS):
    # Measure both edges of each stroke. Fit their common translation with
    # fixed radii so that a bad camera scale cannot be fitted away.
    offsets = np.linspace(-1.2, 1.2, 25)
    radii = (radii_mm[:, None, None] + offsets) / scale
    x, y = centre
    for iteration in range(2):
        u = (x + radii*rays[:, 0, None]).reshape(-1, 25).astype('f')
        v = (y + radii*rays[:, 1, None]).reshape(-1, 25).astype('f')
        samples = cv2.remap(contrast, u, v, cv2.INTER_LINEAR)
        profiles = samples.reshape(len(radii_mm), len(rays), -1)
        dark = profiles > .45
        widths = dark.sum(axis=2)
        good = ((widths >= 12) & (widths <= 18) & ~dark[:, :, 0] & ~dark[:, :, -1]
                & (np.diff(dark, axis=2).sum(axis=2) == 2))
        coverage = float(good.mean(axis=1).min())
        if coverage < .8:
            raise ValueError('ring_coverage_or_scale')
        # Interpolate threshold crossings instead of rounding both edges
        # to the nearest sample (which can hide small systematic offsets).
        def crossing(values):
            i = np.argmax(values > .45, axis=2).clip(min=1)
            a, b = np.take_along_axis(values, np.stack((i-1, i), axis=2), axis=2).transpose(2, 0, 1)
            return offsets[i-1] + .1*(.45-a)/np.maximum(b-a, 1e-6)

        error = (crossing(profiles) - crossing(profiles[:, :, ::-1]))/2
        if iteration == 0:
            dx, dy = np.linalg.lstsq(rays[np.where(good)[1]], error[good], rcond=None)[0]
            x, y = x + float(dx)/scale, y + float(dy)/scale
    rms = float(np.sqrt(np.mean(error[good]**2)))
    if rms > .18 or any(abs(row[mask].mean()) > .18 for row, mask in zip(error, good)):
        raise ValueError('ring_residual')
    return (x, y), coverage, rms


def _number(ink, centre, scale):
    # Compare all three assumed glyphs including surrounding blank space.
    x, y = map(round, centre)
    r = round(16/scale)
    crop = ink[y-r:y+r, x-r:x+r]
    if crop.shape != (2*r, 2*r):
        raise ValueError('digit_missing')
    scores = []
    for n in (1, 2, 3):
        template = np.zeros((2*r-8, 2*r-8), np.uint8)
        font, size, stroke = cv2.FONT_HERSHEY_SIMPLEX, .8/scale, round(1.6/scale)
        (w, h), _ = cv2.getTextSize(str(n), font, size, stroke)
        cv2.putText(template, str(n), (r-4-w//2, r-4+h//2), font, size, 255, stroke)
        template = (template >= 128).astype(np.uint8)*255
        overlap = cv2.matchTemplate(crop, template, cv2.TM_CCORR).max()/255.**2
        scores.append((2*float(overlap)/(cv2.countNonZero(crop)+cv2.countNonZero(template)), n))
    best, runner, _ = sorted(scores, reverse=True)
    if best[0] < .84 or best[0]-runner[0] < .14:
        raise ValueError('digit_ambiguous')
    return best[1]


def _contrast(gray, mm_per_px):
    if not isinstance(gray, np.ndarray) or gray.dtype != np.uint8 or gray.ndim != 2 or not gray.size:
        raise ValueError('invalid_frame')
    if not .2 <= mm_per_px <= .5:
        raise ValueError('invalid_scale')
    smooth = cv2.GaussianBlur(gray, (3, 3), .65)
    paper = cv2.morphologyEx(smooth, cv2.MORPH_CLOSE, np.ones((17, 17), np.uint8))
    contrast = 1. - smooth.astype(np.float32)/np.maximum(paper, 1)
    ink = (contrast > .45).astype(np.uint8)*255
    return contrast, ink


def _measure(gray, mm_per_px, radii_mm):
    contrast, ink = _contrast(gray, mm_per_px)
    single = _seed(ink, mm_per_px)
    centre, coverage, rms = _fit(contrast, single, mm_per_px, radii_mm)
    return ink, centre, single, coverage, rms


def locate_empty_mark(gray, mm_per_px):
    """Detect independently of the mission's requested number, or reject."""
    ink, centre, single, coverage, rms = _measure(gray, mm_per_px, _RADII)
    return Mark(_number(ink, centre, mm_per_px), centre, single, coverage, rms)


class ParkedMarks:
    """One new exposure per dock; one use at the same stopped, stowed visit.

    parked() returns (station, motion_epoch) or None. The epoch must change
    even if the wheels move and stop again between two reads.
    """

    def __init__(self, camera, *, capture, parked, heading, now_ms, max_age_ms=80):
        self.camera = camera
        self.capture = capture
        self.parked = parked
        self.heading = heading
        self.now_ms = now_ms
        self.max_age_ms = max_age_ms
        self._last_frame = None
        self._pending = None
        self.captured_ms = self.mark = self.reason = None

    def _locate(self, image, yaw):
        return locate_empty_mark(image, self.camera.mm_per_px)

    def observe_mark(self, station, ring):
        self._pending = self.captured_ms = self.mark = self.reason = None
        visit = self.parked()
        if visit is None or visit[0] != station:
            self.reason = 'not_parked'
            return None
        requested = self.now_ms()
        frame = self.capture()
        if frame is None:
            self.reason = 'missing_frame'
            return None
        self.captured_ms, image = frame
        if type(self.captured_ms) is not int or not requested <= self.captured_ms <= self.now_ms():
            self.reason = 'invalid_frame_time'
            return None
        if self._last_frame is not None and self.captured_ms <= self._last_frame:
            self.reason = 'replayed_frame'
            return None
        self._last_frame = self.captured_ms
        yaw = self.heading()
        if yaw is None or not math.isfinite(yaw):
            self.reason = 'invalid_projection_or_heading'
            return None
        try:
            self.mark = self._locate(image, yaw)
        except ValueError as exc:
            self.reason = str(exc)
            return None
        if type(ring) is not int or self.mark.number != ring:
            self.reason = 'wrong_number'
            return None
        offset = self.camera.project(self.mark.centre_px)
        if not all(math.isfinite(a) for a in offset):
            self.reason = 'invalid_projection_or_heading'
            return None
        if not self._valid(visit):
            return None
        self._pending = visit, ring, offset
        return *offset, yaw

    def _valid(self, visit):
        if self.parked() != visit:
            self.reason = 'park_changed'
        elif not 0 <= self.now_ms()-self.captured_ms <= self.max_age_ms:
            self.reason = 'expired_frame'
        else:
            return True
        return False

    def take_offset(self, station, ring):
        pending, self._pending = self._pending, None
        if pending is None:
            return None
        visit, number, offset = pending
        if station == visit[0] and type(ring) is int and ring == number and self._valid(visit):
            return offset
        return None


class RoughingRecoveryMarks(ParkedMarks):
    """Wide rectified roughing view, increasing numbers towards image right.

    Use only for recovery. The cap and visible rings must be from the same
    exposure. A covered number requires at least one readable adjacent mark.
    """

    def __init__(self, camera, *, height_mm, **kwargs):
        super().__init__(camera, **kwargs)
        if not math.isfinite(height_mm) or height_mm <= 60:
            raise ValueError('invalid_camera_height')
        self.top = GroundCamera(camera.principal_px, camera.origin_m,
                                camera.mm_per_px * (height_mm-60)/height_mm)
        self._piece_frame = None

    def observe_mark(self, station, ring):
        self._piece_frame = None
        if station != 'roughing':
            self._pending = None
            self.reason = 'wrong_station'
            return None
        return super().observe_mark(station, ring)

    def _locate(self, image, yaw):
        if not isinstance(image, np.ndarray) or image.ndim != 3 or image.shape[2] != 3 or image.dtype != np.uint8:
            raise ValueError('invalid_frame')
        scale = self.camera.mm_per_px
        if not .2 <= scale <= .5:
            raise ValueError('invalid_scale')
        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        u = round(self.camera.principal_px[0])
        half = round(64/scale)
        step = round(150/scale)
        if u < half+step or gray.shape[1] <= u+half+step:
            raise ValueError('narrow_view')
        target = gray[:, u-half:u+half+1]
        _, centre, single, coverage, rms = _measure(target, scale, _RADII[2:])
        identities = set()
        for side in (-1, 1):
            start = u-half+side*step
            try:
                neighbour = locate_empty_mark(gray[:, start:start+2*half+1], scale)
            except ValueError:
                continue
            dx = neighbour.centre_px[0] + side*step - centre[0]
            dy = neighbour.centre_px[1] - centre[1]
            if math.hypot(dx*scale-side*150, dy*scale) > 2.:
                raise ValueError('neighbour_spacing')
            identities.add(neighbour.number-side)
        if len(identities) != 1 or not identities <= {1, 2, 3}:
            raise ValueError('neighbour_ambiguous')
        self._crop = image[:, u-half:u+half+1].copy()
        self._left = u-half
        return Mark(identities.pop(), (centre[0]+self._left, centre[1]),
                    (single[0]+self._left, single[1]), coverage, rms)

    def take_offset(self, station, ring):
        pending = self._pending
        offset = super().take_offset(station, ring)
        self._piece_frame = pending if offset is not None else None
        return offset

    def observe_piece(self, ring, colour):
        pending, self._piece_frame = self._piece_frame, None
        if pending is None or pending[1] != ring or not self._valid(pending[0]):
            return None
        hits = detect_blocks(self._crop, colour, expected_cap_radius_px=15/self.top.mm_per_px)
        if len(hits) != 1 or not self._valid(pending[0]):
            return None
        x, y = hits[0]['center_px']
        return self.top.project((x+self._left, y))


@dataclass(frozen=True)
class Site:
    ground: tuple[float, float]
    colour: int | None
    cap: tuple[float, float] | None


def _occupied(crop, centre, scale):
    # Only the three saturated preliminary colours are commissioned here.
    # A partially obscured or unreadable digit is not proof of occupancy.
    x, y = map(round, centre)
    r = round(12/scale)
    patch = crop[y-r:y+r, x-r:x+r]
    if patch.shape[:2] != (2*r, 2*r):
        raise ValueError('site_clipped')
    fraction = np.mean(cv2.cvtColor(patch, cv2.COLOR_BGR2HSV)[:, :, 1] > 120)
    if fraction > .95:
        return True
    if fraction > .01:
        raise ValueError('site_obstructed')
    return False


def _local_site(target, camera, top, left):
    scale = camera.mm_per_px
    gray = cv2.cvtColor(target, cv2.COLOR_BGR2GRAY)
    # The 50 mm collar of a second layer projects larger than a floor
    # collar. Require one intact floor silhouette as well as a 60 mm cap.
    mask = cv2.inRange(cv2.cvtColor(target, cv2.COLOR_BGR2HSV), (0, 121, 0), (180, 255, 255))
    box = None
    if cv2.countNonZero(mask):
        points = cv2.findNonZero(mask)
        base, radius = cv2.minEnclosingCircle(points)
        if (abs(radius*scale-25) > 1.5 or cv2.countNonZero(mask) < .94*math.pi*radius**2):
            raise ValueError('single_collar_unconfirmed')
        box = cv2.boundingRect(points)
    contrast, ink = _contrast(gray, scale)
    single = _seed(ink, scale)
    local, coverage, rms = _fit(contrast, single, scale, _RADII if box is None else _RADII[2:])
    centre = (local[0]+left, local[1])
    digit = None
    if box is None:
        digit = _number(ink, local, scale)
    elif not _occupied(target, local, scale):
        raise ValueError('site_obstructed')

    ground = camera.project(centre)
    colour = cap = None
    if box is not None:
        x0, y0, width, height = box
        x0, y0 = x0-4, y0-4
        if x0 < 0 or y0 < 0:
            raise ValueError('site_clipped')
        roi = target[y0:y0+height+8, x0:x0+width+8]
        hits = [h for code in (1, 2, 3) for h in detect_blocks(
            roi, code, expected_cap_radius_px=15/top.mm_per_px)]
        if len(hits) != 1:
            raise ValueError('single_cap_unconfirmed')
        x, y = hits[0]['center_px']
        cap = top.project((x+x0+left, y+y0))
        colour = hits[0]['code']
        collar = camera.project((base[0]+left, base[1]))
        if not math.dist(collar, cap) <= .001:
            raise ValueError('cap_collar_mismatch')
        if not math.dist(ground, cap) <= .010:
            raise ValueError('cap_outside_ring')
    return (digit, centre, (single[0]+left, single[1]), coverage, rms,
            Site(ground, colour, cap))


class RowMarks(ParkedMarks):
    """Three physical marks in one exposure, with independently calibrated order.

    A symmetric row cannot identify its ends if the camera handedness or
    station numbering is unknown. Never infer either from the requested ID.
    """

    def __init__(self, camera, *, height_mm, station, increasing_u, **kwargs):
        super().__init__(camera, **kwargs)
        if station not in ('roughing', 'staging') or type(increasing_u) is not bool:
            raise ValueError('uncalibrated_row')
        if not math.isfinite(height_mm) or height_mm <= 120:
            raise ValueError('invalid_camera_height')
        self.station = station
        self.direction = 1 if increasing_u else -1
        if not .2 <= camera.mm_per_px <= .5:
            raise ValueError('invalid_scale')
        if height_mm/(height_mm-60) <= 1.12:
            raise ValueError('layer_scales_overlap')
        self.top = GroundCamera(camera.principal_px, camera.origin_m,
                                camera.mm_per_px * (height_mm-60)/height_mm)

    def observe_mark(self, station, ring):
        self.site = None
        if station != self.station:
            self._pending = self.mark = self.captured_ms = None
            self.reason = 'wrong_station'
            return None
        return super().observe_mark(station, ring)

    def take_site(self, ring):
        if self.take_offset(self.station, ring) is not None:
            return self.site
        return None

    def _locate(self, image, yaw):
        if (not isinstance(image, np.ndarray) or not image.size or image.dtype != np.uint8
                or image.ndim != 3 or image.shape[2] != 3):
            raise ValueError('invalid_frame')
        scale = self.camera.mm_per_px
        angle = math.remainder(yaw - (math.pi/2 if self.station == 'roughing' else 0.), math.tau)
        if abs(angle) > .01:
            raise ValueError('row_heading')
        u = round(self.camera.principal_px[0])
        half = round(64/scale)
        step = 150/scale
        if min(u, image.shape[1]-1-u) < half+round(2*step):
            raise ValueError('narrow_view')
        left = u-half
        target = image[:, left:u+half+1]
        digit, centre, single, coverage, rms, site = _local_site(target, self.camera, self.top, left)
        labels = {} if digit is None else {0: digit}

        # Off-axis sidewalls hide the outward arcs. Fit both transverse arcs
        # on four circles at every candidate, including the two far ends.
        rays = _RAYS[abs(_RAYS[:, 0]) < .5]
        slots = [0]
        for k in (-2, -1, 1, 2):
            start = left+round(k*step)
            crop = image[:, start:start+2*half+1]
            expected = (centre[0]+k*step*math.cos(angle)-start, centre[1]+k*step*math.sin(angle))
            contrast, mask = _contrast(cv2.cvtColor(crop, cv2.COLOR_BGR2GRAY), scale)
            try:
                point, _, _ = _fit(contrast, expected, scale, _RADII[2:], rays)
            except ValueError:
                continue
            slots.append(k)
            if not _occupied(crop, point, scale):
                labels[k] = _number(mask, point, scale)
        if len(slots) != 3 or max(slots)-min(slots) != 2:
            raise ValueError('row_ambiguous')
        number = 2-self.direction*(min(slots)+1)
        if any(n != number+self.direction*k for k, n in labels.items()):
            raise ValueError('row_number_conflict')

        self.site = site
        return Mark(number, centre, single, coverage, rms)


@dataclass(frozen=True)
class WristPose:
    # Measured optical centre in the body frame, with a new epoch on any motion.
    epoch: int
    forward: float
    left: float
    height: float
    yaw: float


class WristMarks(ParkedMarks):
    """Two stopped views from one downward camera, using the Rev2 model.

    tracked_pose must be a current wheel estimate anchored by this station's
    parked scan, never a commanded waypoint. The map is indexed by printed ID.
    """

    def __init__(self, *, station, points, tracked_pose, select_view, wrist_pose, **kwargs):
        super().__init__(None, **kwargs)
        if station not in ('roughing', 'staging') or len(points) != 3:
            raise ValueError('invalid_station_map')
        self.station = station
        self.points = tuple(points)
        self.tracked_pose = tracked_pose
        self.select_view = select_view
        self.wrist_pose = wrist_pose
        self.view = self.site = None

    def _valid(self, visit):
        if self.wrist_pose() != self.view:
            self.reason = 'wrist_changed'
            return False
        if self.tracked_pose() != self.anchor:
            self.reason = 'anchor_changed'
            return False
        return super()._valid(visit)

    def _check_neighbours(self, image, matrix, centre, number, yaw):
        # The far end of the row is out of frame. Test the near arcs of each
        # adjacent site directly in this exposure, not a stored site image.
        angle = yaw - (math.pi/2 if self.station == 'roughing' else 0.)
        axis = np.array((math.cos(angle), math.sin(angle)))
        for sign in (-1, 1):
            # Both stations in figure 1 increase towards body left.
            expected = 1 <= number-sign <= 3
            neighbour = np.array(centre)+sign*axis*(150/.32)
            mid = neighbour-sign*axis*(39/.32)
            patch = matrix.copy()
            patch[:, 2] += np.array((46., 46.))-mid
            corners = np.array([[0, 0], [0, 92], [92, 0], [92, 92]], np.float32)
            pixels = cv2.transform(corners[None, :, :], cv2.invertAffineTransform(patch))[0]
            if np.any(pixels < 1) or np.any(pixels > (638, 478)):
                raise ValueError('adjacent_view_clipped')
            gray = cv2.warpAffine(image, patch, (93, 93))
            contrast, mask = _contrast(cv2.cvtColor(gray, cv2.COLOR_BGR2GRAY), .32)
            if not expected:
                if cv2.countNonZero(mask) > 40:
                    raise ValueError('unexpected_neighbour')
                continue
            rays = _RAYS[(_RAYS @ axis)*sign < -.975]
            try:
                _fit(contrast, neighbour-mid+46., .32, _RADII[2:], rays)
            except ValueError as exc:
                raise ValueError('adjacent_arcs_missing') from exc

    def _locate(self, exposure, yaw):
        if not isinstance(exposure, tuple) or len(exposure) != 2 or exposure[0] != self.view:
            raise ValueError('wrong_exposure_pose')
        image = exposure[1]
        if not isinstance(image, np.ndarray) or image.dtype != np.uint8 or image.shape != (480, 640, 3):
            raise ValueError('invalid_frame')
        pose = self.anchor
        if (not isinstance(pose, tuple) or len(pose) != 3 or not all(map(math.isfinite, pose))
                or abs(math.remainder(pose[2]-yaw, math.tau)) > .01):
            raise ValueError('unanchored_pose')
        view = self.view
        # Resample only the central 128 mm square. This normalizes the detector
        # scale; the image contains no pixels outside the native camera frame.
        native = 2*view.height*1000*math.tan(1.05/2)/640
        scale = .32
        if math.sqrt(2)*64/native >= 239:
            raise ValueError('wrist_view_clipped')
        matrix = cv2.getRotationMatrix2D((319.5, 239.5), math.degrees(view.yaw), native/scale)
        matrix[:, 2] += (200-319.5, 200-239.5)
        crop = cv2.warpAffine(image, matrix, (401, 401))
        origin = (view.forward, view.left)
        self.camera = GroundCamera((200., 200.), origin, scale)
        top = GroundCamera((200., 200.), origin, scale*(view.height-.060)/view.height)
        digit, centre, single, coverage, rms, self.site = _local_site(crop, self.camera, top, 0)
        f, left = self.site.ground
        c, s = math.cos(yaw), math.sin(yaw)
        world = (pose[0]+c*f-s*left, pose[1]+s*f+c*left)
        matches = [i for i, p in enumerate(self.points, 1) if math.dist(world, p) <= .015]
        if len(matches) != 1:
            raise ValueError('map_ambiguous')
        if digit is not None and digit != matches[0]:
            raise ValueError('map_number_conflict')
        if digit is None:
            self._check_neighbours(image, matrix, centre, matches[0], yaw)
        return Mark(matches[0], centre, single, coverage, rms)

    def observe_mark(self, station, ring):
        self._pending = self.mark = self.site = self.captured_ms = self.reason = None
        visit = self.parked()
        if station != self.station or visit is None or visit[0] != station:
            self.reason = 'not_parked'
            return None
        self.anchor = self.tracked_pose()
        for index in (0, 1):
            if self.parked() != visit or self.select_view(index) is not True or self.parked() != visit:
                self.reason = 'view_unconfirmed'
                return None
            self.view = self.wrist_pose()
            v = self.view
            if (not isinstance(v, WristPose) or type(v.epoch) is not int
                    or not all(map(math.isfinite, (v.forward, v.left, v.yaw, v.height)))
                    or not .185 <= v.height <= .334):
                self.reason = 'invalid_wrist_pose'
                return None
            obs = super().observe_mark(station, ring)
            if obs is None:
                return None
            if index == 0:
                first, start, stamp = self.site, self.view, self.captured_ms
                self._pending = None  # A first view alone never authorizes a transfer.
        if self.now_ms()-stamp > 600:
            self._pending = None
            self.reason = 'views_timeout'
            return None
        second = self.site
        baseline = math.hypot(v.forward-start.forward, v.left-start.left)
        if (v.epoch <= start.epoch or not .012 <= baseline <= .024
                or first.colour != second.colour or math.dist(first.ground, second.ground) > .0005
                or (first.cap is not None and math.dist(first.cap, second.cap) > .0005)):
            self._pending = None
            self.reason = 'views_disagree'
            return None
        if second.cap is not None:
            # Both estimates are in the same stopped body frame. Average only
            # after checking the two independently sampled silhouettes.
            cap = tuple((a+b)/2 for a, b in zip(first.cap, second.cap))
            self.site = Site(second.ground, second.colour, cap)
        return obs

    def take_site(self, ring):
        if self.take_offset(self.station, ring) is not None:
            return self.site
        return None
