"""Runtime adapter that binds mission ordering to Pi navigation and mechanisms.

The low-level drivers stay injectable because the UART/PWM details are not
frozen. This module fixes the high-level station and action contract used by
``raspberry_pi.mission``.
"""

from __future__ import annotations

from dataclasses import dataclass, field
import json
import math
from pathlib import Path
import time
from typing import Callable, Protocol

from .kinematics import integrate, waypoint_command
from .mission import perform_task_with_ledger
from .task_plan import competition_task


class MissionNavigator(Protocol):
    def go_to(self, station: str) -> None:
        """Drive to ``raw``, ``roughing`` or ``staging`` and confirm arrival."""

    def dock(self, station: str, ring: int | None) -> tuple | None:
        """Return independently observed work pose, or None for single-stop fixtures."""


class MissionMechanism(Protocol):
    def load_raw(self, tray: int, colour: int) -> bool: ...
    def place_roughing(self, tray: int, colour: int, ring: int) -> bool: ...
    def recover_roughing(self, tray: int, colour: int, ring: int) -> bool: ...
    def place_staging(self, tray: int, colour: int, ring: int) -> bool: ...
    def confirm_batch(self, state: str, order: list[int]) -> bool: ...


class MissionRoutePlanner(Protocol):
    linear_limit: float
    yaw_limit: float
    def plan(self, start, goal) -> dict: ...
    def transition_time(self, start, end) -> float: ...
    def edge_allowed(self, start, end) -> bool: ...


class MissionNavigationError(RuntimeError):
    pass


class MissionMechanismError(RuntimeError):
    pass


class WheelPoseTracker:
    """Accumulate body increments from the existing four-wheel feedback path."""

    def __init__(self, initial_pose=(0.0, 0.0, 0.0), *, heading=None):
        if len(initial_pose) != 3 or not all(math.isfinite(value) for value in initial_pose):
            raise ValueError("initial_pose must be a finite SE(2) pose")
        self.pose = tuple(float(value) for value in initial_pose)
        self.heading = heading

    def __call__(self):
        return self.pose

    def advance(self, delta):
        """WheelGuard owns report continuity and supplies each increment once."""
        if self.heading is not None:
            # Source supplies a fresh, field-aligned yaw in radians for this
            # wheel round, or None when the heading reference is unavailable.
            yaw = self.heading()
            if yaw is None or not math.isfinite(yaw):
                raise MissionNavigationError('heading_unavailable')
            delta = (*delta[:2], math.remainder(yaw - self.pose[2], math.tau))
        self.pose = integrate(self.pose, delta)


class PlannedStationNavigator:
    """Use the existing bounded planner and delegate each segment to a driver."""

    def __init__(self, planner: MissionRoutePlanner, pose_provider: Callable[[], tuple],
                 drive_segment: Callable[[tuple, float], None], stations: dict[str, tuple],
                 *, arrival_confirm: Callable[[str, tuple], bool]):
        self.planner = planner
        self.pose_provider = pose_provider
        self.drive_segment = drive_segment
        self.stations = dict(stations)
        self.arrival_confirm = arrival_confirm
        self.last_plan = None

    def dock(self, station, ring):
        """Single-stop fixtures perform every action at the confirmed station."""
        return None

    def go_to(self, station: str) -> None:
        if station not in self.stations:
            raise MissionNavigationError(f"unknown station: {station}")
        start = tuple(self.pose_provider())
        target = tuple(self.stations[station])
        plan = self.planner.plan(start, target)
        self.last_plan = plan
        if plan.get("status") != "ok":
            raise MissionNavigationError(f"route_{plan.get('status', 'invalid')}")
        path = plan["path"]
        if not path or tuple(path[-1]) != target:
            raise MissionNavigationError("route_missing_goal")
        self._follow_path(station, start, path)
        self._confirm_station(station, target)

    def _follow_path(self, station, start, path):
        target = tuple(path[-1])
        previous = start
        # A zero-length route still needs fresh stopped-wheel observations.
        for waypoint in path[1:] or [target]:
            waypoint = tuple(waypoint)
            duration_s = self.planner.transition_time(previous, waypoint)
            self.drive_segment(waypoint, duration_s)
            previous = waypoint

    def _confirm_station(self, station, target):
        try:
            confirmed = self.arrival_confirm(station, target)
        except Exception as exc:
            raise MissionNavigationError(f"arrival_confirmation_error:{station}: {exc}") from exc
        if confirmed is not True:
            raise MissionNavigationError(f"arrival_unconfirmed:{station}")


class DriveLinkMissionNavigator(PlannedStationNavigator):
    """Run planned segments through an injected closed-loop ``DriveLink``.

    ``drive_link_factory`` returns a context manager such as
    ``lambda: DriveLink(serial_port)``. The factory is deliberately injected so
    offline tests can use a memory-backed link and production code can choose
    the serial setup without this module knowing about UART details.
    """

    def __init__(self, planner: MissionRoutePlanner, tracker: WheelPoseTracker,
                 drive_link_factory: Callable[[], object], stations: dict[str, tuple], *,
                 arrival_confirm: Callable[[str, tuple], bool],
                 parked_fix: Callable[[str, tuple], tuple] | None = None, gain: float = 3.):
        self.drive_link_factory = drive_link_factory
        self.tracker = tracker
        self.parked_fix = parked_fix
        self.gain = gain
        super().__init__(planner, tracker, self._drive_segment, stations,
                         arrival_confirm=arrival_confirm)

    def _confirm_station(self, station, target):
        if self.parked_fix is not None:
            try:
                measured = self.parked_fix(station, self.tracker.pose)
            except (OSError, ValueError) as exc:
                raise MissionNavigationError(f"station_fix_failed:{station}: {exc}") from exc
            # One short docking correction, never retry a failed final confirmation.
            if not waypoint_command(measured, target, position_tolerance=.020)[1]:
                raise MissionNavigationError(f"outside_docking_window:{station}")
            self.tracker.pose = tuple(measured)
            if not waypoint_command(measured, target, position_tolerance=.0025, yaw_tolerance=.005)[1]:
                if not self.planner.edge_allowed(measured, target):
                    raise MissionNavigationError("correction_outside_clearance")
                self._drive_segment(target, self.planner.transition_time(measured, target))
        super()._confirm_station(station, target)

    def _waypoint_command(self, pose, target):
        return waypoint_command(
            pose, target, position_tolerance=.0025, yaw_tolerance=.005, gain=self.gain,
            linear_limit=min(.12, self.planner.linear_limit),
            yaw_limit=min(.5, self.planner.yaw_limit))

    def _drive_segment(self, target, duration_s, *, via=()):
        goals = iter((*via, target))
        current = next(goals)

        def command():
            nonlocal current
            pose = self.tracker.pose
            while True:
                if not self.planner.edge_allowed(pose, current):
                    raise MissionNavigationError("correction_outside_clearance")
                velocity, reached = self._waypoint_command(pose, current)
                if not reached:
                    return tuple(round(value * 1000) for value in velocity)
                # Keep the final goal active for DriveLink's post-stop drift check.
                following = next(goals, None)
                if following is None:
                    return None
                current = following

        # Allow for wheel saturation and the proportional approach near the target.
        timeout_ms = math.ceil((duration_s * 2 + 3) * 1000)
        try:
            with self.drive_link_factory() as link:
                link.drive_until(command, timeout_ms, on_increment=self.tracker.advance)
        except OSError as exc:
            raise MissionNavigationError(f"drive_segment_failed: {exc}") from exc


class CallbackMissionMechanism:
    """Only True confirms the observed transfer, not merely dispatching a request."""

    def __init__(self, load_raw: Callable, place_roughing: Callable,
                 recover_roughing: Callable, place_staging: Callable,
                 confirm_batch: Callable):
        self._callbacks = {
            "load_raw": load_raw,
            "place_roughing": place_roughing,
            "recover_roughing": recover_roughing,
            "place_staging": place_staging,
            "confirm_batch": confirm_batch,
        }

    def _call(self, name, *args):
        try:
            result = self._callbacks[name](*args)
        except Exception as exc:
            raise MissionMechanismError(f"{name}_failed: {exc}") from exc
        if result is not True:
            raise MissionMechanismError(f"{name}_unconfirmed")

    def load_raw(self, tray: int, colour: int) -> None:
        self._call("load_raw", tray, colour)

    def place_roughing(self, tray: int, colour: int, ring: int) -> None:
        self._call("place_roughing", tray, colour, ring)

    def recover_roughing(self, tray: int, colour: int, ring: int) -> None:
        self._call("recover_roughing", tray, colour, ring)

    def place_staging(self, tray: int, colour: int, ring: int) -> None:
        self._call("place_staging", tray, colour, ring)

    def confirm_batch(self, state: str, order: list[int]) -> None:
        self._call("confirm_batch", state, list(order))


@dataclass
class PiMissionRobot:
    """Mission-facing robot made from one navigator and one mechanism driver."""

    navigator: MissionNavigator
    mechanism: MissionMechanism | CallbackMissionMechanism
    on_event: Callable[[dict], None] | None = None
    station: str = field(init=False, default="raw")

    def __post_init__(self):
        # A driver supplied directly must meet the same confirmation contract.
        driver = self.mechanism
        if not isinstance(driver, CallbackMissionMechanism):
            self.mechanism = CallbackMissionMechanism(
                driver.load_raw, driver.place_roughing, driver.recover_roughing,
                driver.place_staging, driver.confirm_batch)

    def _event(self, state: str, **data) -> None:
        if self.on_event is not None:
            self.on_event({"state": state, **data})

    def _go_to(self, station):
        self.station = station
        self.navigator.go_to(station)
        self._event(f"{station}_route")

    def go_to_raw(self) -> None:
        self._go_to("raw")

    def go_to_roughing(self) -> None:
        self._go_to("roughing")

    def go_to_staging(self) -> None:
        self._go_to("staging")

    def _dock(self, ring=None):
        pose = self.navigator.dock(self.station, ring)
        if pose is not None:
            self._event("work_docked", station=self.station, ring=ring, pose=pose)

    def load_raw(self, tray: int, colour: int) -> None:
        self._dock()
        self.mechanism.load_raw(tray, colour)
        self._event("raw_pick", tray=tray, code=colour)

    def place_roughing(self, tray: int, colour: int, ring: int) -> None:
        self._dock(ring)
        self.mechanism.place_roughing(tray, colour, ring)
        self._event("roughing_confirmed", tray=tray, code=colour, ring=ring)

    def recover_roughing(self, tray: int, colour: int, ring: int) -> None:
        self._dock(ring)
        self.mechanism.recover_roughing(tray, colour, ring)
        self._event("roughing_retrieve", tray=tray, code=colour, ring=ring)

    def place_staging(self, tray: int, colour: int, ring: int) -> None:
        self._dock(ring)
        self.mechanism.place_staging(tray, colour, ring)
        self._event("staging_confirmed", tray=tray, code=colour, ring=ring)

    def batch_confirm(self, state: str, order: list[int]) -> None:
        self.mechanism.confirm_batch(state, list(order))
        self._event(state, codes=list(order))

    def event(self, state: str, **data) -> None:
        self._event(state, **data)


class JsonlMissionLog:
    """Append timestamped runtime rows in the format used by the batch audit."""

    def __init__(self, path: str | Path, *, clock: Callable[[], float] = time.monotonic):
        self.path = Path(path)
        self.clock = clock
        self.stream = self.path.open("w", encoding="utf-8")

    def __call__(self, row: dict) -> None:
        record = {"time_s": self.clock(), **row}
        self.stream.write(json.dumps(record, ensure_ascii=False, separators=(",", ":")) + "\n")
        self.stream.flush()

    def close(self) -> None:
        self.stream.close()

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc, tb):
        self.close()


_LEDGER_STATES = {"task_confirmed", "batch_loaded", "roughing_confirmed",
                  "batch_recovered", "staging_confirmed"}


def run_logged_task(navigator, mechanism, task, path, *, clock=time.monotonic, **kwargs):
    """Run a Pi task and write an audit-ready JSONL execution record."""
    parsed = competition_task(task) if isinstance(task, str) else task
    external_sink = kwargs.pop("event_sink", None)
    prepare_next_batch = kwargs.pop("prepare_next_batch", None)
    active_batch = 1
    with JsonlMissionLog(path, clock=clock) as log:
        log({"state": "task_confirmed", "batch": 1,
             "observation": {"text": parsed["text"]}})

        def runtime_event(row):
            if row.get("state") not in _LEDGER_STATES:
                log({"batch": active_batch, **row})

        def ledger_event(row):
            log(row)
            if external_sink is not None:
                external_sink(row)

        def refill_next_batch(task_value, batch_index):
            nonlocal active_batch
            active_batch = batch_index + 1
            robot.station = "raw"
            if prepare_next_batch is None:
                return
            if prepare_next_batch(task_value, batch_index) is not True:
                raise MissionMechanismError("batch_refill_unconfirmed")
            log({"state": "batch_refill_confirmed", "batch": batch_index + 1,
                 "codes": list(task_value["batches"][batch_index])})

        robot = PiMissionRobot(navigator, mechanism, runtime_event)
        try:
            result = perform_task_with_ledger(robot, parsed,
                                              event_sink=ledger_event,
                                              prepare_next_batch=refill_next_batch,
                                              **kwargs)
        except Exception as exc:
            log({"state": "failure", "batch": active_batch, "station": robot.station,
                 "failure": str(exc)})
            raise
        log({"state": "complete", "batch": kwargs.get("batch_count", 2),
             "ledger": result["ledger"]})
        return result
