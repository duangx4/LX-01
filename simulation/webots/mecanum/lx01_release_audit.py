"""Check each handoff at the instant of the actual jaw command."""
from collections import deque
import json
import math
from pathlib import Path


FINGERS = {"left_jaw", "right_jaw"}
STEP_S = .004
NEEDED = 5
EPS_S = 1e-8


def grip_transitions(folder):
    """A positive target after closure is an opening, including a partial opening."""
    closed_at = None
    releases = []
    previous = -1.
    with (folder / "mobile_actuators.jsonl").open(encoding="utf-8") as stream:
        for line in stream:
            row = json.loads(line)
            if row["device"] != "arm_grip" or row["method"] != "setPosition":
                continue
            t, target = float(row["time_s"]), float(row["value"])
            if not all(map(math.isfinite, (t, target))) or t < previous:
                raise ValueError("invalid_grip_command")
            previous = t
            if target <= 0:
                if closed_at is None:
                    closed_at = t
            elif closed_at is not None:
                releases.append((closed_at, t))
                closed_at = None
    return releases, closed_at


def check_window(samples, closed_at, opened_at, expected, code=None):
    faults = set()
    last = samples[-1] if samples else None
    if len(samples) != NEEDED or not last or abs(last["t"]-opened_at) > EPS_S:
        faults.add("missing_pre_open_steps")
    for i, row in enumerate(samples):
        if code is not None and row.get("material_code") != code:
            faults.add("wrong_material")
        if row["t"] <= closed_at or abs(opened_at-row["t"] - (len(samples)-1-i)*STEP_S) > EPS_S:
            faults.add("missing_pre_open_steps")
        contacts = set(row["material_contacts"])
        if not FINGERS <= contacts:
            faults.add("bilateral_grip_missing")
        if expected not in contacts:
            faults.add("intended_support_missing")
            continue
        bottom = row["material_world_m"][2] - .030
        points = row.get("support_points_world_m", {}).get(expected, [])
        if not any(len(point) == 3 and abs(point[2]-bottom) <= .001 for point in points):
            faults.add("bottom_support_unproven")
    bottom = last["material_world_m"][2] - .030 if last else None
    surface = {"floor": 0., "bench": .090}.get(expected)
    return {"open_s": opened_at, "close_s": closed_at, "expected_support": expected,
            "material_code": last.get("material_code") if last else None,
            "contacts_before_open": last["material_contacts"] if last else [],
            "last_observation_s": last["t"] if last else None,
            "bottom_height_m": bottom,
            "destination_gap_m": bottom-surface if surface is not None and bottom is not None else None,
            "violations": sorted(faults)}


def audit_release(folder, bench_destination=False, *, order=None, retrieve=False):
    """Return independent release safety and batch completion evidence.

    The simulator logs one observation per physics step before the controller
    can issue the next command at that same simulation time. Later contact
    (including the following step) cannot justify that opening.
    """
    folder = Path(folder)
    codes = tuple(order) if order is not None else (None,)
    if order is not None and (len(codes) not in (1, 3) or len(set(codes)) != len(codes)
                              or any(type(c) is not int or not 1 <= c <= 6 for c in codes)):
        raise ValueError("expected one or three distinct competition colours")
    expected = [(support, c) for support in ("tray", "bench" if bench_destination else "floor")
                for c in codes]
    if retrieve:
        expected.append(expected[-1])
    commands, releases, violations = [], [], []
    window = deque(maxlen=NEEDED)
    pending_close = None
    held_abort = False
    free_steps = held_steps = longest_free = longest_held = 0
    suspended_bottom = 0.
    try:
        commands, pending_close = grip_transitions(folder)

        def check_next():
            i = len(releases)
            support, code = expected[i] if i < len(expected) else ("unexpected_release", None)
            release = check_window(window, *commands[i], support, code)
            releases.append(release)
            violations.extend(f"release_{i+1}:{reason}" for reason in release["violations"])

        previous = -1.
        with (folder / "mobile_trace.jsonl").open(encoding="utf-8") as stream:
            for line in stream:
                row = json.loads(line)
                t = row["t"]
                if not math.isfinite(t) or t <= previous:
                    raise ValueError("invalid_trace_time")
                if retrieve and len(commands) >= 3:
                    support = expected[-1][0]
                    surface = .090 if bench_destination else 0.
                    gap = row["material_world_m"][2] - .030 - surface
                    contacts = set(row["material_contacts"])
                    first_open = commands[1][1]
                    reclose, second_open = commands[2]
                    consecutive = abs(t - previous - STEP_S) <= EPS_S
                    if first_open < t <= reclose and contacts == {support} and abs(gap) <= .001:
                        free_steps = free_steps + 1 if consecutive else 1
                        longest_free = max(longest_free, free_steps)
                    else:
                        free_steps = 0
                    if reclose < t <= second_open and contacts == FINGERS and gap >= .035:
                        held_steps = held_steps + 1 if consecutive else 1
                        longest_held = max(longest_held, held_steps)
                        suspended_bottom = max(suspended_bottom, gap)
                    else:
                        held_steps = 0
                previous = t
                while len(releases) < len(commands) and commands[len(releases)][1] < t-EPS_S:
                    check_next()
                window.append(row)
        while len(releases) < len(commands):
            check_next()
        if not window:
            violations.append("missing_trace")
        held_abort = (pending_close is not None and bool(window)
                      and window[-1]["t"] > pending_close
                      and FINGERS <= set(window[-1]["material_contacts"]))
        if pending_close is not None and not held_abort:
            violations.append("closed_without_verified_hold")
    except (OSError, ValueError, KeyError, TypeError, IndexError) as exc:
        violations.append(f"invalid_evidence:{exc}")
    complete = len(commands) == len(expected) and pending_close is None
    retrieval = {}
    if retrieve:
        retrieval = {"longest_free_support_s": longest_free * STEP_S,
                     "longest_suspended_grasp_s": longest_held * STEP_S,
                     "peak_verified_clearance_m": suspended_bottom}
        if longest_free < 50 or longest_held < 50:
            violations.append("physical_retrieval_unproven")
    safe = not violations
    return {"ok": safe and complete, "safe": safe, "complete": complete,
            "held_abort": held_abort, "release_count": len(commands),
            "releases": releases, "violations": violations, **retrieval}
