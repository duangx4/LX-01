"""Fixed map, simulated wheel UART and independent parked scans; no simulator process."""
import math
from pathlib import Path
import tempfile
import unittest

from raspberry_pi.mission_runtime import (CallbackMissionMechanism, DriveLinkMissionNavigator,
                                          MissionNavigationError, WheelPoseTracker, run_logged_task)
from raspberry_pi.planner import Planner, TransferPlanner
from raspberry_pi.station_lidar_match import ParkedStationCheck
from raspberry_pi.task_ledger_batch import audit_file
from simulation.webots.arena.model import load_config
from simulation.webots.mecanum.lidar_mount import extrinsics
from simulation.webots.mecanum.lx01_station_stops import scan_heading
from simulation.webots.mecanum.lx01_timed_replay import pi_ledger_window
from simulation.webots.mecanum.scene import fixture_layout
from tests.pi_motion_bench import PARAMS, WheelBench
from tests.test_pi_logged_e2e import Inventory, SECOND
from tests.test_station_lidar_match import scan_circles


RAW = (.00891, .855457, math.pi/2)
STAGING = (-.88, .15, 0.)


def rough_scan(x):
    return x, -.85, scan_heading('roughing', (x, -.85, math.pi/2))


class ArenaBench(WheelBench):
    def __init__(self, start, traction=1.):
        super().__init__()
        self.pose = start
        self.traction = traction
        self.layout, obstacles = fixture_layout(load_config())
        self.planner = TransferPlanner(self.layout, PARAMS)
        self.stations = {'raw': RAW, 'roughing': rough_scan(.15), 'staging': STAGING}
        self.rim = dict(name='turntable_rim', center_m=self.layout.raw_material_center,
                        radius_m=self.layout.raw_material_disc_radius)
        self.circles = [(self.rim['center_m'], self.rim['radius_m'])]
        self.circles.extend(((o.x, o.y), o.radius_m) for o in obstacles)
        sx, sy, _, angle = extrinsics(math.pi/3)
        self.sensor = (sx, sy, angle)
        self.scans = 0
        self.before = []
        self.check = ParkedStationCheck(self.scan, self.sensor, [self.rim], clock=self.clock)

    def clock(self):
        return self.ms / 1000

    def scan(self, station):
        if any(self.rpm):
            raise ValueError('scan_while_moving')
        self.sleep(.1)
        self.scans += 1
        x, y, yaw = self.pose
        sx, sy, angle = self.sensor
        x += sx*math.cos(yaw) - sy*math.sin(yaw)
        y += sx*math.sin(yaw) + sy*math.cos(yaw)
        c, s = math.cos(yaw + angle), math.sin(yaw + angle)
        circles = [(((u-x)*c + (v-y)*s, (v-y)*c - (u-x)*s), radius)
                   for (u, v), radius in self.circles]
        return self.clock(), scan_circles(circles), yaw + (self.scans % 3 - 1)*.0002

    def localize(self, station, prior):
        measured = self.check.measure(station, prior)
        self.before.append((station, self.ms, self.pose))
        return measured

    def observe_station(self, station, target):
        if not self.check(station, target):
            return False
        self.arrivals.append((station, self.ms, self.pose))
        return True

    def heading(self):
        # Synthetic independent IMU, quantized to the existing centidegree scale.
        return math.radians(round(math.degrees(math.remainder(self.pose[2], math.tau))*100)/100)

    def navigator(self, *, with_heading=False):
        tracker = WheelPoseTracker(self.pose, heading=self.heading if with_heading else None)
        return DriveLinkMissionNavigator(self.planner, tracker, self.link,
                                         self.stations, arrival_confirm=self.observe_station,
                                         parked_fix=self.localize, gain=3.5 if with_heading else 3.)

    def check_sweep(self):
        # Independently sweep the physical model, not the planned or encoder path.
        audit = Planner(self.layout, PARAMS)
        poses = [p for _, _, p in self.commands] + [self.pose]
        return all(audit.edge_allowed(a, b) for a, b in zip(poses, poses[1:]))


class TimedInventory(Inventory):
    # 213+312+312+231 only. Seed 42, 20261209-112902-a4825f7e, 329.972 s
    # replay: verified_s minus close_s in ms. No successes or scores imported.
    durations = (
        (3060, 3160, 4088), (5416, 3160, 3376), (2940, 3064, 4024), (5380, 3168, 3360),
        (5128, 3108, 3720), (5428, 3176, 3372), (3000, 3052, 4048), (7040, 4716, 4896),
    )

    def __init__(self, port):
        super().__init__(port)
        self.completed_ms = []

    def timed(self, action):
        def execute(tray, colour, *ring):
            phase, index = divmod(len(self.completed_ms), 3)
            if tray != index or any(self.port.rpm):
                return False
            self.port.sleep(self.durations[phase][index]/1000)
            if not action(tray, colour, *ring):
                return False
            self.completed_ms.append(self.port.ms)
            return True
        return execute

    def driver(self):
        return CallbackMissionMechanism(self.timed(self.load), self.timed(self.place),
                                        self.timed(self.recover), self.timed(self.stack), self.confirm)


def run_transfers(path, traction=.996, *, with_heading=False):
    port = ArenaBench(RAW, traction)
    inventory = TimedInventory(port)
    nav = port.navigator(with_heading=with_heading)

    def start_batch(task, index, order, roughing, staging):
        x = port.layout.roughing_placements[roughing[0]-1][0]
        nav.stations['roughing'] = rough_scan(x)

    run_logged_task(nav, inventory.driver(), SECOND, path, clock=port.clock,
                    on_batch_start=start_batch,
                    prepare_next_batch=lambda task, index: inventory.stacks == [[1], [3], [2]])
    return port, inventory


class ArenaTransferTests(unittest.TestCase):
    def test_heading_assisted_transfers_gain_a_confirmation_under_slip(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / 'heading.jsonl'
            port, inventory = run_transfers(path, .994, with_heading=True)
            self.assertTrue(port.check_sweep())
            self.assertEqual(audit_file(path)['status'], 'complete')
            self.assertEqual(inventory.stacks, [[1, 7], [3, 9], [2, 8]])
            window = pi_ledger_window(path)
            self.assertEqual(window['confirmation_events'], 16)
            self.assertEqual(window['first_missing']['slot'], 3)

    def test_excess_slip_must_not_cut_clearance_to_complete(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / 'blocked.jsonl'
            with self.assertRaisesRegex(MissionNavigationError, 'correction_outside_clearance'):
                run_transfers(path, .99, with_heading=True)
            audit = audit_file(path)
            self.assertEqual((audit['status'], audit['confirmation_events']), ('unknown', 3))

    def test_heading_wrap_and_loss_do_not_fall_back_to_wheels(self):
        samples = iter([-math.pi+.01, None])
        tracker = WheelPoseTracker((0., 0., math.pi-.01), heading=lambda: next(samples))
        tracker.advance((.001, 0., 0.))
        self.assertAlmostEqual(tracker.pose[2], math.pi+.01)
        self.assertAlmostEqual(tracker.pose[0], -.001, places=7)
        with self.assertRaisesRegex(MissionNavigationError, 'heading_unavailable'):
            tracker.advance((.001, 0., 0.))

    def test_final_scan_veto_after_adjustment_is_terminal(self):
        port = ArenaBench((RAW[0], RAW[1]-.012, RAW[2]))
        nav = port.navigator()
        nav.tracker.pose = RAW
        nav.arrival_confirm = lambda station, target: False
        with self.assertRaisesRegex(MissionNavigationError, 'arrival_unconfirmed:raw'):
            nav.go_to('raw')
        self.assertEqual(port.resets, 2)
        self.assertEqual(len(port.before), 1)
        self.assertFalse(any(port.rpm))

    def test_two_batches_with_slip_and_timed_inventory(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / 'transfers.jsonl'
            port, inventory = run_transfers(path)
            self.assertTrue(port.check_sweep())
            self.assertEqual(len(port.arrivals), 6)
            self.assertEqual(len(inventory.completed_ms), 24)
            self.assertEqual(inventory.stacks, [[1, 7], [3, 9], [2, 8]])
            self.assertEqual(inventory.tray + inventory.rough, [None]*6)
            self.assertEqual(audit_file(path)['confirmation_events'], 24)
            at_180 = pi_ledger_window(path)
            self.assertEqual(at_180['status'], 'incomplete')
            self.assertEqual(at_180['confirmation_events'], 15)
            self.assertEqual(at_180['first_missing']['type'], 'roughing_placed')
            last = inventory.completed_ms[-1]
            self.assertEqual(pi_ledger_window(path, (last-1)/1000)['confirmation_events'], 23)
            self.assertEqual(pi_ledger_window(path, last/1000)['confirmation_events'], 24)

    def test_missing_lower_piece_does_not_confirm_timed_stack(self):
        port = ArenaBench(STAGING)
        port.arrivals.append(('staging', 0, STAGING))
        inventory = TimedInventory(port)
        inventory.completed_ms = [0]*21
        inventory.tray = [9, 7, 8]
        with self.assertRaisesRegex(RuntimeError, 'place_staging_unconfirmed'):
            inventory.driver().place_staging(0, 3, 2)
        self.assertEqual(inventory.tray[0], 9)
        self.assertEqual(len(inventory.completed_ms), 21)

    def test_occupied_pose_is_not_hidden_by_nearby_clear_pose(self):
        port = ArenaBench(STAGING)
        # Both centres quantize to -0.896 m, but only one clears the staging zone.
        self.assertTrue(port.planner.allowed((-.8945, 0., 0.)))
        self.assertFalse(port.planner.allowed((-.896, 0., 0.)))

    def test_west_turn_requires_clearance_and_a_fresh_fix(self):
        start = rough_scan(.15)
        port = ArenaBench(start, .996)
        self.assertFalse(port.planner.edge_allowed(start, STAGING))
        nav = port.navigator()
        nav.go_to('staging')
        self.assertTrue(port.check_sweep())
        self.assertGreater(len(nav.last_plan['path']), 2)
        self.assertGreater(math.dist(port.before[0][2][:2], STAGING[:2]), .005)
        self.assertLess(math.dist(port.pose[:2], STAGING[:2]), .005)
        self.assertEqual(port.scans, 6)
        self.assertTrue(any(port.before[0][1] < t < port.arrivals[0][1] for t, _, _ in port.commands))

    def test_outside_docking_window_never_moves_from_the_scan(self):
        port = ArenaBench((RAW[0], RAW[1]-.025, RAW[2]))
        nav = port.navigator()
        nav.tracker.pose = RAW
        with self.assertRaisesRegex(MissionNavigationError, 'outside_docking_window'):
            nav.go_to('raw')
        self.assertFalse(port.commands)
        self.assertFalse(port.arrivals)
