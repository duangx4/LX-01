"""In-memory wheel plant. Only serialized wheel reports go back to the controller."""
import math
import struct

from raspberry_pi.bridge_wire import WHEEL_REPORT, decode, decode_motion, encode
from raspberry_pi.drive import DriveLink
from raspberry_pi.kinematics import forward, integrate, inverse, waypoint_command
from raspberry_pi.mission_runtime import DriveLinkMissionNavigator, WheelPoseTracker
from raspberry_pi.planner import Planner
from raspberry_pi.self_test import _MemoryPort
from raspberry_pi.wheel_feedback import FORWARD_SIGNS, GEOMETRY


PARAMS = dict(GEOMETRY, length_m=.28, width_m=.26, max_linear_m_s=.12,
              max_yaw_rad_s=.5, max_wheel_rad_s=.079 / GEOMETRY['wheel_radius_m'])
STATIONS = {'raw': (.16, 0., 0.), 'roughing': (.16, .14, .35), 'staging': (0., .14, 0.)}


class BenchMap:
    def check_robot_pose(self, x, y, yaw, *, length, width):
        return {'allowed': max(abs(x), abs(y)) + math.hypot(length, width)/2 < .5}


class WheelBench(_MemoryPort):
    motion_params = PARAMS
    rpm_per_tick = 1

    def __init__(self, fault=None):
        super().__init__([])
        self.fault = fault
        self.traction = .8 if fault == 'slip' else 1.
        self.pose = (0., 0., 0.)
        self.rpm = self.target = (0,)*4
        self.counts = [0.]*4
        self.samples = [0]*4
        self.commands = []
        self.arrivals = []
        self.resets = 0
        self.roll_until = 0

    def navigator(self, stations=STATIONS):
        return DriveLinkMissionNavigator(Planner(BenchMap(), PARAMS), WheelPoseTracker(),
                                         self.link, stations, arrival_confirm=self.observe_station)

    def link(self):
        return DriveLink(self, clock=lambda: self.ms / 1000, sleep=self.sleep)

    def observe_station(self, station, target):
        self.arrivals.append((station, self.ms, self.pose))
        return not any(self.rpm) and waypoint_command(self.pose, target)[1]

    def reset_input_buffer(self):
        self.resets += 1
        self.index = len(self.reports)

    @property
    def in_waiting(self):
        return len(self.reports[self.index]) if self.index < len(self.reports) else 0

    def write(self, data):
        frame = decode(data)
        if frame['type'] == 2:
            if self.fault == 'rollback' and any(self.rpm):
                self.target = self.rpm = (-8,)*4
                self.roll_until = self.ms + 120
            elif self.fault != 'rolling':
                self._stop_wheels()
        else:
            velocity = decode_motion(frame)
            self.commands.append((self.ms, velocity, self.pose))
            rates = inverse(*(v / 1000 for v in velocity), self.motion_params)
            self.target = tuple(round(rate * 60 / math.tau) for rate in rates)
        return super().write(data)

    def _stop_wheels(self):
        self.target = self.rpm = (0,)*4

    def _integrate(self, turns, dt):
        self.pose = integrate(self.pose, forward([r * math.tau * self.traction for r in turns], PARAMS))

    def sleep(self, seconds):
        end = self.ms + round(seconds * 1000)
        while self.ms < end:
            # A mechanism action can finish between wheel sample ticks.
            dt = min(5 - self.ms % 5, end - self.ms)
            if self.ms == self.roll_until:
                self.target = self.rpm = (0,)*4
            if self.ms % 20 == 0:
                delta = [t-r for t, r in zip(self.target, self.rpm)]
                scale = max(1, max(map(abs, delta)) / self.rpm_per_tick)
                self.rpm = tuple(r+d/scale for r, d in zip(self.rpm, delta))
            turns = [round(r) * dt / 60000 for r in self.rpm]
            if self.fault == 'jam':
                turns = [0.]*4
            if self.fault == 'disturbed' and 680 <= self.ms < 1280:
                turns[0] *= .45
                turns[2] *= .45
            for i, sign in enumerate(FORWARD_SIGNS):
                self.counts[i] += turns[i] * sign * 65536
            self._integrate(turns, dt)
            self.ms += dt
            # Four 10 ms slots with replies 5 ms into each slot.
            if self.ms % 10 == 5:
                i = self.ms % 40 // 10
                self.samples[i] = round(self.counts[i])
            if self.ms % 40 == 0 and not (self.fault == 'lost' and self.ms >= 680):
                negative = sum(1 << i for i, v in enumerate(self.samples) if v < 0)
                payload = bytes((15, negative)) + b''.join(
                    struct.pack('<BI', age, abs(v)) for age, v in zip((35, 25, 15, 5), self.samples))
                self.reports.append(encode(WHEEL_REPORT, self.ms // 40, self.ms, payload))
