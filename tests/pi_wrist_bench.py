"""Single Rev2 wrist camera for the two stationary work areas. No device I/O."""
from dataclasses import asdict
import json
import math
from pathlib import Path
from time import perf_counter

import cv2
import numpy as np

from raspberry_pi.station_vision import WristMarks, WristPose
from simulation.webots.mecanum.lx01_gcs_pace import world_motor_limits
from simulation.webots.mecanum.lx01_pick import PIVOT, RAIL, ik
from tests.pi_mark_bench import RowBench, render
from tests.pi_roughing_bench import ArmPlant, Disc


_MANIFEST = Path(__file__).resolve().parents[1] / 'simulation/webots/protos/meshes/lx01_rev2/mesh_manifest.json'
_STEP = json.loads(_MANIFEST.read_text(encoding='utf8'))
_OFFSET = (-.000217433, .074999831, .140001373)
_HOME = tuple(a+b for a, b in zip(_STEP['home_tcp_body_m'], _OFFSET))
_FOCAL = 320/math.tan(1.05/2)


def mark_joints(index, left=0.):
    return ik(-.245, left+(-.008, .008)[index], .190+_OFFSET[2], _HOME, _STEP['lift_limits_m'])


def wrist_pose(epoch, q):
    a = q['arm_yaw']
    c, s = math.cos(a), math.sin(a)
    dx, dy = (_HOME[i]-PIVOT[i]+q['arm_reach']*RAIL[i] for i in range(2))
    return WristPose(epoch, PIVOT[0]+c*dx-s*dy, PIVOT[1]+s*dx+c*dy,
                     _HOME[2]+q['arm_lift'], a)


def wrist_image(port, station, pose):
    """Project individual floor textures and material silhouettes to native pixels."""
    image = np.full((480, 640, 3), 230, np.uint8)
    c, s = math.cos(pose.yaw), math.sin(pose.yaw)

    def pixel(point, z):
        f, left = port.body_xy(point)
        f, left = f-pose.forward, left-pose.left
        k = _FOCAL/(pose.height-z)
        return (319.5+k*(s*f-c*left), 239.5-k*(c*f+s*left))

    rough = station == 'roughing'
    points = port.layout.roughing_placements if rough else port.layout.staging_placements
    yaw = port.pose[2] + pose.yaw - (math.pi/2 if rough else 0.)
    for i, point in enumerate(points):
        px = pixel(point, 0.)
        transform = cv2.getRotationMatrix2D((200., 200.), -math.degrees(yaw), .00032*_FOCAL/pose.height)
        transform[:, 2] += np.array(px)-200
        tile = render(i+1, (200., 200.))
        frame = cv2.warpAffine(tile, transform, (640, 480), borderValue=230)
        np.minimum(image, frame[:, :, None], out=image)
    inv = port.inventory
    angle = np.linspace(0, math.tau, 180, endpoint=False)
    rays = np.column_stack((np.cos(angle), np.sin(angle)))
    for i in range(3):
        pieces = [inv.rough[i]] if rough else inv.stacks[i]
        for level, piece in enumerate(pieces):
            if piece is None:
                continue
            name = 'ring' if rough else ('staging' if not level else 'stack')
            point = inv.arm.ring_xy[name, i+1]
            colour = port.disc.colours[(piece-1) % 6]
            rims = []
            for h, radius in ((level*.060, .025), ((level+1)*.060, .015)):
                rim = pixel(point, h)+rays*radius*_FOCAL/(pose.height-h)
                rims.append(np.rint(rim*256).astype(np.int32))
            hull = cv2.convexHull(np.vstack(rims))
            cv2.fillConvexPoly(image, hull, tuple(v//2 for v in colour), shift=8)
            cv2.fillConvexPoly(image, rims[1], colour, shift=8)
    return image


class WristDisc(Disc):
    # lx01_cargo.wait_for_cap: two views, not two wrist cameras.
    scale = (_HOME[2]-.150)/_FOCAL
    # Prefer fewer 5.88 rad sweeps in this model; not a hardware setting.
    switch_after = (8, 8)
    watch_reach = -.102

    def __init__(self, port, motion):
        super().__init__(port, motion)
        self.index = 0
        self.frames = []
        self.switches = []
        self.pick = None

    def watch(self, reach=None):
        self.port.sleep(.16)
        self.port.epoch += 1
        self.port.view = wrist_pose(self.port.epoch, dict(arm_yaw=(2.94, -2.94)[self.index],
                                                        arm_reach=self.watch_reach if reach is None else reach,
                                                        arm_lift=0.))
        return True

    def next_view(self):
        self.index = 1-self.index
        # Bounded joint, not a continuous turret. Count the long way around
        # at the simulated unloaded speed ceiling before the settle interval.
        delta = abs((2.94, -2.94)[self.index]-self.port.view.yaw)
        self.switches.append((self.port.ms, self.pick, delta))
        self.port.sleep(delta/world_motor_limits()['yawMaxRate'])
        return self.watch()

    @staticmethod
    def reachable(point):
        try:
            ik(*point, .148, _STEP['home_tcp_body_m'], _STEP['lift_limits_m'])
            return True
        except RuntimeError:
            return False

    def capture(self, interval_ms):
        if self.pick != len(self.port.inventory.picks):
            self.pick = len(self.port.inventory.picks)
            self.watch()
        self.port.sleep(interval_ms/1000)
        view = self.port.view
        image = self.render(view)
        self.frames.append((self.port.ms, self.pick, asdict(view)))
        return self.port.ms, (view, image)

    def render(self, view):
        c, s = math.cos(view.yaw), math.sin(view.yaw)
        image = np.full((480, 640, 3), 100, np.uint8)
        for piece, point in self.positions().items():
            f, left = self.port.body_xy(point)
            f, left = f-view.forward, left-view.left
            x = 319.5+(s*f-c*left)/self.scale
            y = 239.5-(c*f+s*left)/self.scale
            cv2.circle(image, (round(x*256), round(y*256)), round(.015/self.scale*256),
                       self.colours[(piece-1) % 6], -1, shift=8)
        return image

    def wrist_pose(self):
        return self.port.view

    def project(self, u, v):
        view = self.port.view
        c, s = math.cos(view.yaw), math.sin(view.yaw)
        f, left = (239.5-v)*self.scale, (319.5-u)*self.scale
        return view.forward+c*f-s*left, view.left+s*f+c*left


class WristArm(ArmPlant):
    def preposition(self, point):
        super().preposition(point)
        q = ik(*point, _STEP['home_tcp_body_m'][2], _STEP['home_tcp_body_m'], _STEP['lift_limits_m'])
        self.port.epoch += 1
        self.port.view = wrist_pose(self.port.epoch, q)


class WristBench(RowBench):
    def __init__(self, inject=None):
        self.views = []
        self.epoch = 0
        self.view = self.anchor = None
        super().__init__(inject, figure_one=True)
        self.disc = WristDisc(self, self.disc.motion)
        self.inventory.arm = WristArm(self.inventory)

    def localize(self, station, prior):
        self.anchor = None
        measured = super().localize(station, prior)
        self.anchor = (station, len(self.arrivals)+1)
        return measured

    def observer(self, station, figure_one):
        points = self.layout.roughing_placements if station == 'roughing' else self.layout.staging_placements
        return WristMarks(station=station, points=points, capture=self.capture, parked=self.parked,
                          heading=self.heading, now_ms=lambda: self.ms, select_view=self.select_view,
                          wrist_pose=lambda: self.view, tracked_pose=lambda: self.tracker.pose
                          if self.anchor == (station, len(self.arrivals)) else None)

    view_left = 0.

    def select_view(self, index):
        # The paired-stop experiment shifts both axes together, preserving the baseline.
        q = mark_joints(index, self.view_left)
        self.epoch += 1
        self.view = wrist_pose(self.epoch, q)
        self.views.append(dict(joints=q, optical=asdict(self.view), tracker=self.tracker.pose))
        self.sleep(.16)  # Timing proxy for positioning/settling, not a motion trace.
        return True

    def capture(self):
        start = perf_counter()
        self.sleep(.080)
        stamp = self.ms
        image = wrist_image(self, self.parked()[0], self.view)
        if self.inject:
            self.inject(self, image)
        self.images.append(image)
        self.views[-1]['stamp'] = stamp
        self.render_ms = (self.render_ms or 0.)+(perf_counter()-start)*1000
        return stamp, (self.view, image)
