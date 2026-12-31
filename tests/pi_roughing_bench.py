"""Offline contact plant. Physical custody changes on lift/open, not on confirmation."""
import math

import cv2
import numpy as np

from raspberry_pi.arena_navigation import ArenaNavigator
from raspberry_pi.mission_runtime import CallbackMissionMechanism
from raspberry_pi.raw_pickup import RawPickup
from raspberry_pi.roughing import Contact, Landing, Roughing
from raspberry_pi.staging import StackSample, Staging
from simulation.webots.mecanum.lx01_pick import ik
from simulation.webots.mecanum.raw_turntable import TurntableMotion
from tests.test_pi_arena_docking import DockBench
from tests.test_pi_arena_transfer import TimedInventory


class FeedbackBench(DockBench):
    def __init__(self, traction=.996, *, motion=None):
        super().__init__(traction)
        self.disc = Disc(self, motion or TurntableMotion(stop_offset_rad=.02))
        self.inventory = FeedbackInventory(self)
        self.mark = None

    def observe_mark(self, station, ring):
        observation = super().observe_mark(station, ring)
        self.mark = (station, ring, self.ms, observation[:2]) if observation else None
        return observation

    def ring_offset(self, ring):
        if self.mark and self.mark[:3] == ('roughing', ring, self.ms):
            return self.mark[3]

    def staging_offset(self, ring):
        if self.mark and self.mark[:3] == ('staging', ring, self.ms):
            return self.mark[3]

    def observe_layers(self, ring):
        return tuple((piece-1) % 6 + 1 for piece in self.inventory.stacks[ring-1])

    def observe_piece(self, ring, colour):
        piece = self.inventory.rough[ring-1]
        if not piece or (piece-1) % 6 + 1 != colour:
            return None
        return tuple(round(a, 4) for a in self.body_xy(self.inventory.arm.ring_xy['ring', ring]))

    def body_xy(self, point):
        x, y, yaw = self.pose
        u, v = point
        c, s = math.cos(yaw), math.sin(yaw)
        return c*(u-x)+s*(v-y), c*(v-y)-s*(u-x)


class Disc:
    # Synthetic rectified top view, 0.32 mm/px. No true centre passed to the driver.
    scale = .00032
    colours = [(0, 0, 240), (0, 220, 220), (240, 0, 0)]

    def __init__(self, port, motion):
        self.port = port
        self.motion = motion
        self.axis = ArenaNavigator.RAW_PICK[1] - port.layout.raw_material_center[1]
        self.windows = [(-m.local_position[0], self.axis-m.local_position[1])
                        for m in port.layout.raw_material_materials]
        self.waits = []

    def positions(self):
        layout = self.port.layout
        angle = self.motion.angle(self.port.clock())
        cx, cy = layout.raw_material_center
        r = layout.raw_material_ring_radius
        batch = 6 if all(self.port.inventory.stacks) else 0
        return {batch+m.color_code: (cx+r*math.cos(angle+m.ring_angle_rad),
                                     cy+r*math.sin(angle+m.ring_angle_rad))
                for m in layout.raw_material_materials if batch+m.color_code in self.port.inventory.raw}

    def capture(self, interval_ms):
        self.port.sleep(interval_ms/1000)
        image = np.full((769, 769, 3), 100, np.uint8)
        for piece, xy in self.positions().items():
            f, l = self.port.body_xy(xy)
            pixel = round(384-(l-self.axis)/self.scale), round(384-f/self.scale)
            cv2.circle(image, pixel, round(.015/self.scale), self.colours[(piece-1) % 6], -1)
        return self.port.ms, image

    def project(self, u, v):
        return (384-v)*self.scale, self.axis+(384-u)*self.scale

    @staticmethod
    def reachable(point):
        try:
            ik(*point, .148)
            return True
        except RuntimeError:
            return False


class FeedbackInventory(TimedInventory):
    def __init__(self, port):
        super().__init__(port)
        self.arm = ArmPlant(self)

    def driver(self):
        rough = Roughing(self.arm, self.port.ring_offset, self.port.observe_piece,
                         take_site=getattr(self.port, 'take_roughing_site', None))
        staging = Staging(self.arm, self.port.staging_offset, self.port.observe_layers,
                          take_site=getattr(self.port, 'take_staging_site', None))
        disc = self.port.disc
        raw = RawPickup(self.arm, disc.capture, disc.project, .015/disc.scale, disc.windows, disc.reachable,
                        next_view=getattr(disc, 'next_view', None), wrist_pose=getattr(disc, 'wrist_pose', None),
                        switch_after=getattr(disc, 'switch_after', (4, 4)),
                        pickup_window=getattr(disc, 'pickup_window', None))

        def observed(station, action):
            def execute(tray, colour, *ring):
                if not self.at(station) or self.port.deployed:
                    return False
                if station == 'raw' and self.tray[tray] is not None:
                    return False
                if not action(tray, colour, *ring):
                    return False
                self.completed_ms.append(self.port.ms)
                return True
            return execute

        return CallbackMissionMechanism(observed('raw', raw.load_raw), observed('roughing', rough.place_roughing),
                                        observed('roughing', rough.recover_roughing),
                                        observed('staging', staging.place_staging), self.confirm)


class ArmPlant:
    # Synthetic phase costs in ms. The residual travel budget keeps the historical
    # close-to-verification baseline comparable. None of these are actuator settings.
    costs = {'close': 260, 'lift': 128, 'lower': 160, 'open': 24, 'observe': 64}

    def __init__(self, inventory):
        self.inv = inventory
        self.port = inventory.port
        self.held = None
        self.ring_xy = {}
        self.stack_samples = []
        self.grounded = True
        self.commands = []
        self.landings = []
        self.tool_bias_mm = (.24, -.16)
        self.index_error_mm = .14
        self.touch_delay_ms = 0
        self.seat_offsets = {}

    def now_ms(self):
        return self.port.ms

    def _start(self, phase):
        self.phase = phase
        self.started = self.now_ms()
        self.commands.append((phase, self.started))

    def _bin(self, site):
        name, number = site
        if name == 'tray':
            return self.inv.tray, number
        if name == 'ring':
            return self.inv.rough, number-1
        raise ValueError(site)

    def _tool_xy(self, offset, eccentricity=(0., 0.)):
        x, y, yaw = self.port.pose
        c, s = math.cos(yaw), math.sin(yaw)
        f, l = [v + bias/1000 + e for v, bias, e in zip(offset, self.tool_bias_mm, eccentricity)]
        return x+c*f-s*l, y+s*f+c*l

    def preposition(self, point):
        # Seed 42 camera_target -> close_s. Reserve the final exposure in this
        # budget; this is a timing proxy, not a model of the vertical stroke.
        approach_ms = (828, 1188, 832, 1192, 1188, 1188)
        self._start('aim')
        self.port.sleep((approach_ms[len(self.inv.picks)]-80)/1000)

    def close(self, source, offset):
        self.source = source
        if source[0] == 'raw':
            points = self.port.disc.positions()
            self.tool = self._tool_xy(offset)
            self.piece = min(points, key=lambda p: math.dist(points[p], self.tool))
            self.initial = points[self.piece]
            self.reachable = True
            self.port.disc.waits.append(self.now_ms() - self.port.docks[-1][2])
            self._start('close')
            return
        items, i = self._bin(source)
        self.piece = items[i]
        self.reachable = self.piece is not None
        if self.reachable:
            if source[0] == 'ring':
                self.eccentricity = self._offset(self.ring_xy[source], self._tool_xy(offset))
            else:
                self.eccentricity = self.seat_offsets.get(self.piece, (0., 0.))
            self.reachable = math.hypot(*self.eccentricity) <= .003
        self._start('close')

    def _offset(self, point, tool):
        f, l = self.port.body_xy(point)
        u, v = self.port.body_xy(tool)
        return f-u, l-v

    def lift(self):
        if self.source[0] == 'raw':
            self.inv.raw.remove(self.piece)
            self.held = self.piece
            self.inv.picks.append(self.held)
        else:
            items, i = self._bin(self.source)
            self.held, items[i] = items[i], None
        self._start('lift')

    def approach(self, target, offset):
        self.target = target
        if target[0] != 'tray':
            self.xy = self._tool_xy(offset, self.eccentricity)
        else:
            f, l = self.eccentricity
            self.xy = (self.index_error_mm/1000 + f, l)
        phase, index = divmod(len(self.inv.completed_ms), 3)
        self.travel_ms = self.inv.durations[phase][index] - sum(self.costs.values())
        if target[0] == 'stack':
            self.travel_ms -= 600  # Already included in the historical verification time.
        self._start('travel')

    def lower(self):
        self._start('lower')

    def open(self):
        name, number = self.target
        if name in ('staging', 'stack'):
            stack = self.inv.stacks[number-1]
            assert self.held and len(stack) == (1 if name == 'stack' else 0)
            stack.append(self.held)
            self.held = None
            self.ring_xy[self.target] = self.xy
            self._start('open')
            return
        items, i = self._bin(self.target)
        assert self.held and items[i] is None
        items[i], self.held = self.held, None
        if self.target[0] == 'ring':
            self.ring_xy[self.target] = self.xy
            self.inv.placements.append((self.piece, self.target[1]))
        else:
            if self.source[0] == 'ring':
                del self.ring_xy[self.source]
            self.seat_offsets[self.piece] = self.xy
        self._start('open')

    def hold(self):
        self._start('hold')

    def _can_seat(self):
        name, ring = self.target
        if name == 'staging':
            return not self.inv.stacks[ring-1]
        if name == 'stack':
            return (len(self.inv.stacks[ring-1]) == 1
                    and math.dist(self.xy, self.ring_xy['staging', ring]) <= .010)
        items, i = self._bin(self.target)
        return items[i] is None

    def sample(self):
        self.port.sleep(.004)
        elapsed = self.now_ms() - self.started
        # A phase completes after five stable samples including its final tick.
        phase = self.phase
        cost = self.travel_ms if phase == 'travel' else self.costs[phase]
        ready = elapsed >= cost - 16
        support, jaws, rise, aligned = None, 2, 40., False
        if phase == 'close':
            support, rise = self.source, 0.
            if self.source[0] == 'raw':
                point = self.port.disc.positions()[self.piece]
                self.eccentricity = self._offset(point, self.tool)
                self.reachable &= math.dist(point, self.initial) <= .0008 and math.hypot(*self.eccentricity) <= .003
            jaws = 2 if ready and self.reachable else 0
        elif phase == 'lift':
            rise = min(40., 35.*elapsed/(cost-16))
        elif phase == 'travel':
            aligned = ready
        elif phase == 'lower':
            aligned = True
            if elapsed >= cost - 16 + self.touch_delay_ms and self._can_seat():
                support = self.target
        elif phase == 'open':
            support, jaws = self.target, 0 if ready else 2
        colour = (self.piece-1) % 6 + 1 if self.piece else 0
        base = None
        if support and support[0] == 'stack':
            base = (self.inv.stacks[support[1]-1][0]-1) % 6 + 1
        return Contact(self.now_ms(), colour, jaws, support, .1 if support else None, rise, aligned,
                       base, base is not None and self.grounded)

    def observe_landing(self):
        self.port.sleep(self.costs['observe']/1000)
        name, number = self.target
        if name in ('staging', 'stack'):
            piece = self.inv.stacks[number-1][-1]
            centre = self.port.layout.staging_placements[number-1]
        else:
            items, i = self._bin(self.target)
            piece = items[i]
            centre = self.port.layout.roughing_placements[i] if name == 'ring' else (0., 0.)
        error = math.dist(self.xy, centre)*1000
        self.landings.append((self.now_ms(), piece, self.target, error))
        return Landing(self.now_ms(), self.target, (piece-1) % 6 + 1, round(error, 2), .1, .25)

    def sample_stack(self):
        self.port.sleep(.004)
        ring = self.target[1]
        lower, upper = self.inv.stacks[ring-1]
        base = self.ring_xy['staging', ring]
        mark = self.port.layout.staging_placements[ring-1]
        offset = math.dist(self.ring_xy['stack', ring], base)*1000
        frame = StackSample(self.now_ms(), ring, lower, upper, (lower-1) % 6 + 1, (upper-1) % 6 + 1,
                            math.dist(base, mark)*1000, 30., offset, 60., .25,
                            self.grounded, offset <= 10., False)
        self.stack_samples.append(frame)
        return frame
