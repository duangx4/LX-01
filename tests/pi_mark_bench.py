"""Synthetic ground camera and independent empty-mark judge. No device I/O."""
from dataclasses import asdict, replace
import math
from time import perf_counter

import cv2
import numpy as np

from raspberry_pi.station_vision import GroundCamera, ParkedMarks, RoughingRecoveryMarks, RowMarks
from tests.pi_roughing_bench import FeedbackBench


CALIBRATION = GroundCamera((200., 200.), (-.245, 0.), .32)
WIDE_CAMERA = GroundCamera((669., 200.), (-.245, 0.), .32)
Y, X = np.indices((401, 401), dtype=np.float32)


def render(number, centre, *, light=1., scene='normal', seed=0):
    """Pixel coverage approximation; dimensions here do not come from the detector."""
    u, v = centre
    distance = np.hypot(X-u, Y-v)*.32
    image = np.full(X.shape, 230, np.float32)
    for diameter in (53, 58, 65, 75, 85, 95):
        if scene == 'fake' and diameter != 95:
            continue
        outer = diameter/2
        coverage = np.clip(.5 + np.minimum(outer-distance, distance-(outer-1.5))/.32, 0, 1)
        image -= 205*coverage
    text = str(number) if scene != 'ambiguous' else '23'
    (w, h), _ = cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, 2.5, 5)
    glyph = np.zeros(image.shape, np.uint8)
    cv2.putText(glyph, text, (round(u)-w//2, round(v)+h//2), cv2.FONT_HERSHEY_SIMPLEX, 2.5, 255, 5)
    image -= glyph*(205./255.)
    if scene == 'covered':
        image[distance <= 25] = 100
    if scene == 'occlusion':
        image[(X > u+108) & (abs(Y-v) < 32)] = 180
    if scene in ('shadow', 'combined'):
        image *= .52+.48*np.clip((X-.3*Y-100)/70, 0., 1.)
    if scene in ('perspective', 'combined'):
        # Residual homography around the optical axis after rectification.
        origin = np.array([[1., 0., -200.], [0., 1., -200.], [0., 0., 1.]])
        warp = np.array([[1., .002, 0.], [0., 1., 0.], [.000009, -.000006, 1.]])
        image = cv2.warpPerspective(image, np.linalg.inv(origin) @ warp @ origin,
                                    (401, 401), borderMode=cv2.BORDER_REPLICATE)
    image *= light
    if scene in ('noise', 'combined'):
        image += np.random.default_rng(seed).normal(0., 9., X.shape)
    return np.clip(image, 0, 255).astype(np.uint8)


def recovery_image(port, *, neighbour=2, shift_mm=0., cap_height=60.):
    """Project the physical row onto a broad view, lens 300 mm above floor."""
    image = np.full((401, 1339, 3), 230, np.uint8)
    for i, point in enumerate(port.layout.roughing_placements):
        label = neighbour if i == 1 else i+1
        if label is None:
            continue
        f, left = port.body_xy(point)
        u = 669-left/.00032 + (shift_mm/.32 if i == 1 else 0.)
        start = round((u-669)/469)*469+469
        if not 0 <= start <= 938:
            continue
        crop = image[:, start:start+401]
        crop[:] = render(label, (u-start, 200-(f+.245)/.00032))[:, :, None]
        piece = port.inventory.rough[i]
        if piece is None:
            continue
        f, left = port.body_xy(port.inventory.arm.ring_xy['ring', i+1])
        colour = np.array(port.disc.colours[(piece-1) % 6])
        silhouette = np.zeros(X.shape, np.uint8)
        for h, radius in [(0., 25.), (cap_height, 15.)]:
            scale = .32*(300-h)/300
            distance = np.hypot((X+start-669)*scale+left*1000, (Y-200)*scale+(f+.245)*1000)
            disc = distance <= radius
            silhouette[disc] = 1
        # Off-axis the top can project beyond the base. Include the sidewall.
        hull = cv2.convexHull(cv2.findNonZero(silhouette))
        cv2.fillConvexPoly(silhouette, hull, 1)
        crop[silhouette != 0] = colour//2
        crop[disc] = colour
    return image


class ImageBench(FeedbackBench):
    """Only raw loading keeps its original observation. No covered-number fallback."""

    def __init__(self, fault=None):
        super().__init__()
        self.camera_fault = fault
        self.images = []
        self.records = []
        camera = replace(CALIBRATION, mm_per_px=.35) if fault == 'scale' else CALIBRATION
        self.marks = ParkedMarks(camera, capture=self.capture, parked=self.parked,
                                 heading=self.heading, now_ms=lambda: self.ms)
        self.recovery = RoughingRecoveryMarks(WIDE_CAMERA, height_mm=300., capture=self.capture_wide,
                                              parked=self.parked, heading=self.heading, now_ms=lambda: self.ms)

    def parked(self):
        if self.arrivals and not self.deployed and not any(self.rpm):
            return self.arrivals[-1][0], (len(self.commands), len(self.arrivals))

    def capture(self):
        if self.camera_fault == 'missing':
            return None
        # Select the physical mark nearest the optical axis, not the requested ID.
        marks = self.layout.roughing_placements
        offsets = [self.body_xy(point) for point in marks]
        index = min(range(3), key=lambda i: math.dist(offsets[i], (-.245, 0.)))
        f, left = offsets[index]
        centre = (200-left/.00032, 200-(f+.245)/.00032)
        number = (index+1) % 3 + 1 if self.camera_fault == 'wrong' else index+1
        scene = 'covered' if self.inventory.rough[index] else 'normal'
        image = render(number, centre, scene=scene)
        self.images.append(image)
        stamp = self.ms
        if self.camera_fault == 'expired':
            self.sleep(.084)
        return stamp, image

    def capture_wide(self):
        image = recovery_image(self)
        self.images.append(image)
        return self.ms, image

    def observe_mark(self, station, ring):
        if station == 'raw':
            return super().observe_mark(station, ring)
        assert station == 'roughing'
        # This prefix fixture schedules three placements, then a recovery.
        # Select the camera by action order, never by simulated occupancy.
        if len(self.records) == 3:
            self.marks = self.recovery
        point = self.layout.roughing_placements[ring-1]
        error = math.dist(self.pose[:2], (point[0], -.88))
        self.docks.append((station, ring, self.ms, error, abs(math.remainder(self.pose[2]-math.pi/2, math.tau))))
        start = perf_counter()
        obs = self.marks.observe_mark(station, ring)
        self.records.append(dict(requested=ring, captured_ms=self.marks.captured_ms,
                                 mark=asdict(self.marks.mark) if self.marks.mark else None,
                                 reason=self.marks.reason, parking_mm=error*1000,
                                 projection_mm=math.dist(obs[:2], self.body_xy(point))*1000 if obs else None,
                                 render_and_detect_ms=(perf_counter()-start)*1000,
                                 closes=sum(op == 'close' for op, _ in self.inventory.arm.commands)))
        return obs

    def ring_offset(self, ring):
        return self.marks.take_offset('roughing', ring)

    def observe_piece(self, ring, colour):
        return self.recovery.observe_piece(ring, colour)


ROW_CAMERA = GroundCamera((1152., 200.), (-.245, 0.), .32)


def draw_piece(image, xy, colour, level=0):
    # Draw in the complete frame. Off-axis stacks can occlude another mark.
    f, left = xy
    discs = []
    for z, radius in ((60*level, 25), (60*(level+1), 15)):
        scale = .32*(300-z)/300
        pos = (1152-left*1000/scale, 200-(f+.245)*1000/scale)
        angles = np.linspace(0, math.tau, 180, endpoint=False)
        points = pos + radius/scale*np.column_stack((np.cos(angles), np.sin(angles)))
        discs.append(np.rint(points*256).astype(np.int32))
    hull = cv2.convexHull(np.vstack(discs))
    cv2.fillConvexPoly(image, hull, tuple(c//2 for c in colour), shift=8)
    cv2.fillConvexPoly(image, discs[-1], colour, shift=8)


def row_image(port, station):
    image = np.full((401, 2305, 3), 230, np.uint8)
    inv = port.inventory
    rough = station == 'roughing'
    marks = port.layout.roughing_placements if rough else port.layout.staging_placements
    for i, point in enumerate(marks):
        f, left = port.body_xy(point)
        u, v = 1152-left/.00032, 200-(f+.245)/.00032
        start = round(u)-200
        lo, hi = max(0, start), min(image.shape[1], start+401)
        image[:, lo:hi] = render(i+1, (u-start, v))[:, lo-start:hi-start, None]
    for i in range(3):
        pieces = [inv.rough[i]] if rough else inv.stacks[i]
        for level, piece in enumerate(pieces):
            if piece is not None:
                name = 'ring' if rough else ('staging' if level == 0 else 'stack')
                xy = port.body_xy(inv.arm.ring_xy[name, i+1])
                draw_piece(image, xy, port.disc.colours[(piece-1) % 6], level)
    return image


class RowBench(FeedbackBench):
    def __init__(self, inject=None, *, figure_one=False):
        super().__init__()
        if figure_one:
            self.layout.roughing_placements = self.layout.roughing_placements[::-1]
        self.inject = inject
        self.records = []
        self.images = []
        # Historical layout.py order, not a calibration for a physical field.
        self.rows = {station: self.observer(station, figure_one)
                     for station in ('roughing', 'staging')}
        self.take_roughing_site = self.rows['roughing'].take_site
        self.take_staging_site = self.rows['staging'].take_site

    parked = ImageBench.parked

    def observer(self, station, figure_one):
        return RowMarks(ROW_CAMERA, height_mm=300., station=station,
                        increasing_u=station == 'roughing' and not figure_one, capture=self.capture,
                        parked=self.parked, heading=self.heading, now_ms=lambda: self.ms)

    def capture(self):
        start = perf_counter()
        stamp = self.ms
        image = row_image(self, self.parked()[0])
        if self.inject:
            self.inject(self, image)
        self.images.append(image)
        self.render_ms = (perf_counter()-start)*1000
        return stamp, image

    def observe_mark(self, station, ring):
        if station == 'raw':
            return super().observe_mark(station, ring)
        row = self.rows[station]
        self.render_ms = None
        start = perf_counter()
        obs = row.observe_mark(station, ring)
        detect_ms = (perf_counter()-start)*1000-(self.render_ms or 0.)
        rough = station == 'roughing'
        marks = self.layout.roughing_placements if rough else self.layout.staging_placements
        point = marks[ring-1]
        goal = self.parking_goal(station, point)
        error = math.dist(self.pose[:2], goal[:2])
        self.docks.append((station, ring, self.ms, error, abs(math.remainder(self.pose[2]-goal[2], math.tau))))
        arm = self.inventory.arm
        piece = arm.ring_xy.get(('ring' if rough else 'staging', ring))
        cap = row.site.cap if obs else None
        self.records.append(dict(station=station, requested=ring, captured_ms=row.captured_ms,
                                 mark=asdict(row.mark) if row.mark else None, reason=row.reason,
                                 parking_mm=error*1000, render_ms=self.render_ms, detect_ms=detect_ms,
                                 projection_mm=math.dist(obs[:2], self.body_xy(point))*1000 if obs else None,
                                 cap_mm=math.dist(cap, self.body_xy(piece))*1000 if cap and piece else None,
                                 closes=sum(op == 'close' for op, _ in arm.commands)))
        return obs

    def parking_goal(self, station, point):
        return (point[0], -.88, math.pi/2) if station == 'roughing' else (-.88, point[1], 0.)
