"""LX-01 scan stops and short, stowed approaches to the working marks."""
import math

from .kinematics import waypoint_command
from .mission_runtime import DriveLinkMissionNavigator, MissionNavigationError


class ArenaNavigator(DriveLinkMissionNavigator):
    RAW_TURN = (0., .902, math.pi)
    RAW_PICK = (0., .9705, math.pi)

    def __init__(self, planner, tracker, drive_link_factory, *, arrival_confirm, parked_fix,
                 travel_ready, observe_mark, gain=3., continuous_turns=False):
        self.layout = planner.layout
        if type(continuous_turns) is not bool:
            raise ValueError('invalid_continuous_turns')
        self.continuous_turns = continuous_turns
        self.travel_ready = travel_ready
        self.observe_mark = observe_mark
        # Scan on the centreline before crossing to either outer ring. A
        # diagonal entry to ring 3 can clip the southeast corner under slip.
        stations = {'raw': (.00891, .855457, math.pi/2),
                    'roughing': (0., -.850, math.pi/2 + math.radians(10)),
                    'staging': (-.88, .15, 0.)}
        super().__init__(planner, tracker, drive_link_factory, stations,
                         arrival_confirm=arrival_confirm, parked_fix=parked_fix, gain=gain)

    def _follow_path(self, station, start, path):
        # Only the transit corner is non-stopping. Never join a scan, a dock,
        # a corrective movement or an arbitrary lattice detour into this leg.
        if self.continuous_turns and station in ('staging', 'raw') and len(path) == 4:
            a, b, c, d = path
            if (tuple(a) == start and b[:2] == c[:2] and a[2] == b[2] and c[2] == d[2]
                    and abs(abs(math.remainder(c[2]-b[2], math.tau))-math.pi/2) < .01):
                duration = sum(self.planner.transition_time(u, v) for u, v in zip(path, path[1:]))
                self._drive_segment(d, duration, via=(b, c))
                return
        super()._follow_path(station, start, path)

    def _drive_segment(self, target, duration_s, *, via=()):
        # Includes short corrections between successive parked scans.
        if self.travel_ready() is not True:
            raise MissionNavigationError('travel_stow_unconfirmed')
        super()._drive_segment(target, duration_s, via=via)

    def _approach(self, target):
        # No A* detours between marks. The segment controller checks the entire edge.
        self._drive_segment(target, self.planner.transition_time(self.tracker.pose, target))

    def _southbound(self):
        start = self.tracker.pose
        south = (0., -.825, math.pi)
        # Leave the dock at constant yaw. The retreat stop is only needed
        # before rotating or when the direct exit to the perimeter is blocked.
        paths = [[start, south]]
        for x in (-.835, .835):
            paths.append([start, (x, .902, math.pi), (x, south[1], math.pi), south])
        for x in (-.86, .86):
            paths.append([start, self.RAW_TURN, (x, .902, math.pi), (x, -.85, math.pi), south])
        for path in paths:
            if all(self.planner.edge_allowed(a, b) for a, b in zip(path, path[1:])):
                for waypoint in path[1:]:
                    self._approach(waypoint)
                return
        # Other layouts still use the bounded general planner from the exit.
        self._approach(self.RAW_TURN)
        self._approach((0., .902, 0.))

    def go_to(self, station):
        if station == 'roughing':
            # Keep the loaded tray at constant yaw down the centre aisle. Turn
            # clear of the forbidden corners, not at the first legal tangent.
            self._southbound()
        super().go_to(station)
        if station == 'raw':
            self._approach(self.RAW_TURN)
            self._approach(self.RAW_PICK)
        elif station == 'roughing':
            self._approach((*self.stations[station][:2], math.pi/2))

    def dock(self, station, ring):
        if station == 'raw':
            mark = self.layout.raw_material_center
            target = self.RAW_PICK
        elif station == 'roughing':
            mark = self.layout.roughing_placements[ring-1]
            target = (mark[0], -.88, math.pi/2)
            self._approach(target)
        else:
            mark = self.layout.staging_placements[ring-1]
            target = (-.88, mark[1], 0.)
            self._approach(target)

        # Fresh body-frame offset to the identified mark plus field heading.
        # A work observation can veto a pick, never replace wheel telemetry.
        observation = self.observe_mark(station, ring)
        if observation is None:
            raise MissionNavigationError(f'work_mark_missing:{station}:{ring}')
        forward, left, yaw = observation
        c, s = math.cos(yaw), math.sin(yaw)
        pose = (mark[0]-c*forward+s*left, mark[1]-s*forward-c*left, yaw)
        if not waypoint_command(pose, target)[1]:
            raise MissionNavigationError(f'work_pose_unconfirmed:{station}:{ring}')
        return pose
