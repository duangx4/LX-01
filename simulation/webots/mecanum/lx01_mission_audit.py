"""Replay two-batch handoffs from physical contacts, gripper commands and cargo trajectories."""
from collections import deque
import json
import math
from pathlib import Path

from raspberry_pi.task_plan import competition_task
from .lx01_pick import SEATS
from .lx01_release_audit import EPS_S, FINGERS, NEEDED, STEP_S, check_window, grip_transitions


def handoffs(task):
    for batch, colours in enumerate(task["batches"]):
        for station, rings, origin in (
            ("tray", [None] * 3, "raw_table"),
            ("rough", task["roughing_slots"][batch], "tray"),
            ("tray", [None] * 3, "floor"),
            ("staging", task["staging_slots"][batch], "tray"),
        ):
            for slot, (colour, ring) in enumerate(zip(colours, rings)):
                support = "tray"
                mark = None
                if station == "rough":
                    mark, support = ((ring - 2) * .15, -1.125), "floor"
                if station == "staging":
                    mark = (-1.125, (ring - 2) * .15)
                    support = f"stack_base_{colour}" if batch else "floor"
                yield dict(batch=batch + 1, material_id=colour + 6 * batch, colour=colour,
                           source=origin, station=station, slot=slot, support=support, mark=mark)


def replay_handoffs(folder, expected):
    commands, pending = grip_transitions(folder)
    if len(commands) > len(expected):
        raise ValueError("extra gripper openings")
    window = deque(maxlen=NEEDED)
    events, faults = [], []
    source_seen, consecutive, longest = False, 0, 0
    last_t = None
    with (folder / "mobile_trace.jsonl").open(encoding="utf8") as trace:
        for line in trace:
            if len(events) == len(commands):
                break
            row = json.loads(line)
            t = row["t"]
            if not math.isfinite(t) or last_t is not None and abs(t - last_t - STEP_S) > EPS_S:
                raise ValueError("missing physical step")
            last_t = t
            window.append(row)
            i = len(events)
            close, opened = commands[i]
            if t <= close:
                continue
            spec = expected[i]
            contacts = set(row["material_contacts"])
            if row.get("material_id") != spec["material_id"] or row.get("material_code") != spec["colour"]:
                raise ValueError(f"wrong physical workpiece between gripper commands {i+1}")
            if spec["source"] in contacts and FINGERS <= contacts:
                source_seen = True
            consecutive = consecutive + 1 if source_seen and contacts == FINGERS else 0
            longest = max(longest, consecutive)
            if t < opened - EPS_S:
                continue
            report = check_window(window, close, opened, spec["support"], spec["colour"])
            report["consecutive_suspended_steps"] = longest
            if not source_seen or longest < 5:
                report["violations"].append("pickup_or_suspension_missing")
            pos = row["material_world_m"]
            if spec["mark"] is not None:
                error = math.dist(pos[:2], spec["mark"])
                report["mark_error_m"] = error
                if error > .010 or not math.isfinite(error):
                    report["violations"].append("wrong_ring")
                level = .060 if spec["support"].startswith("stack_base_") else 0.
                if abs(pos[2] - .030 - level) > .0015:
                    report["violations"].append("wrong_layer")
            events.append({**spec, **report})
            faults.extend(f"handoff_{i+1}:{v}" for v in report["violations"])
            source_seen, consecutive, longest = False, 0, 0
    if len(events) != len(expected) or pending is not None:
        faults.append("incomplete_physical_sequence")
    return commands, events, faults


def cargo_journeys(folder, expected, commands):
    # Third insertion through first retrieval: raw→rough and rough→staging in each batch.
    trips = []
    for index in (2, 8, 14, 20):
        if index + 1 >= len(commands):
            break
        trips.append(dict(start=commands[index][1], end=commands[index+1][0],
                         ids=[spec["material_id"] for spec in expected[index-2:index+1]],
                         first_xy=None, last_xy=None, last_t=None, max_gap=0., peak_offset=0., samples=0))
    last = None
    with (folder / "cargo_trace.jsonl").open(encoding="utf8") as trace:
        for line in trace:
            row = json.loads(line)
            if last is not None and row["t"] <= last["t"]:
                raise ValueError("nonmonotonic cargo trace")
            last = row
            for trip in trips:
                if not trip["start"] <= row["t"] <= trip["end"]:
                    continue
                errors = []
                for slot, item_id in enumerate(trip["ids"]):
                    item = row["items"][str(item_id)]
                    errors.append(math.dist(item["in_tray_m"], (*SEATS[slot], .033)))
                if not all(map(math.isfinite, errors)):
                    raise ValueError("nonfinite tray reading")
                trip["peak_offset"] = max(trip["peak_offset"], *errors)
                if trip["first_xy"] is None:
                    trip["first_xy"] = row["body_world_m"][:2]
                trip["last_xy"] = row["body_world_m"][:2]
                trip["max_gap"] = max(trip["max_gap"], row["t"] - (trip["last_t"] or trip["start"]))
                trip["last_t"] = row["t"]
                trip["samples"] += 1
    for trip in trips:
        trip["ok"] = bool(trip["samples"] and trip["max_gap"] <= .064001 and
                          trip["end"] - trip["last_t"] <= .064001 and trip["peak_offset"] <= .004 and
                          math.dist(trip["first_xy"], trip["last_xy"]) >= .5)
    return trips, last


def raw_motion(folder, expected):
    """Replay free workpiece travel and settling before the six wrist detections."""
    result = json.loads((folder / "result.json").read_text(encoding="utf8"))
    targets = [e for e in result["events"] if e["event"] == "camera_target"]
    order = [e["material_id"] for e in expected if e["source"] == "raw_table"]
    if [e["material_id"] for e in targets] != order:
        raise ValueError("raw target order differs from the scanned batches")
    measures = {e["material_id"]: dict(capture_s=e["time_s"], span_m=0., quiet=[]) for e in targets}
    with (folder / "cargo_trace.jsonl").open(encoding="utf8") as stream:
        for line in stream:
            row = json.loads(line)
            t = row["t"]
            for piece, stat in measures.items():
                if t > stat["capture_s"] or str(piece) not in row["items"]:
                    continue
                xy = row["items"][str(piece)]["world_m"][:2]
                origin = stat.setdefault("first_xy", xy)
                stat["span_m"] = max(stat["span_m"], math.dist(origin, xy))
                if t >= stat["capture_s"] - .512:
                    stat["quiet"].append(xy)
    for stat in measures.values():
        quiet = stat.pop("quiet")
        stat["quiet_samples"] = len(quiet)
        stat["settled_span_m"] = max((math.dist(p, q) for p in quiet for q in quiet), default=None)
        stat["ok"] = (stat["span_m"] > .05 and len(quiet) >= 8 and stat["settled_span_m"] < .001)
    return measures


def stack_settling(path, task):
    """Recheck contact points and all six independent physical identities after withdrawal."""
    rings = dict(zip(task["batches"][0], task["staging_slots"][0]))
    stats = {colour: {"samples": 0, "supported": 0, "last_t": None} for colour in rings}
    nodes = {}
    with path.open(encoding="utf8") as stream:
        for line in stream:
            row = json.loads(line)
            colour = row["lower_id"]
            stat = stats[colour]
            if row["upper_id"] != colour + 6:
                raise ValueError("wrong upper/lower pair")
            for name in ("lower", "upper"):
                piece, node = row[name + "_id"], row[name + "_node_id"]
                if nodes.setdefault(piece, node) != node:
                    raise ValueError("workpiece identity changed")
            if stat["last_t"] is not None and abs(row["t"] - stat["last_t"] - STEP_S) > EPS_S:
                raise ValueError("missing stack observation")
            mark = (-1.125, (rings[colour] - 2) * .15)
            lower, upper = row["lower"], row["upper"]
            contacts = set(row["upper_contacts"])
            support = f"stack_base_{colour}"
            if (contacts - {support} or math.dist(lower[:2], mark) > .010 or
                    math.dist(upper[:2], lower[:2]) > .010 or row["tilt_deg"] > 3 or
                    abs(lower[2] - .030) > .0015 or abs(upper[2] - lower[2] - .060) > .0015):
                raise ValueError("unsettled or misplaced stack")
            stat["supported"] += int(support in contacts and any(abs(p[2]) <= .001 for p in row["base_floor_points"])
                                     and any(abs(p[2] - (lower[2]+.030)) <= .001 for p in row["between"]))
            stat["last_t"], stat["samples"] = row["t"], stat["samples"] + 1
    ok = (len(set(nodes.values())) == 6 and
          all(s["samples"] >= 150 and s["supported"] >= .8*s["samples"] for s in stats.values()))
    return {"ok": ok, "physical_node_ids": nodes, "by_lower_id": stats}


def audit_mission(folder, task):
    folder = Path(folder)
    task = competition_task(task if isinstance(task, str) else task["text"])
    expected = list(handoffs(task))
    result = {"ok": False, "task": task["text"], "violations": []}
    faults = result["violations"]
    try:
        commands, events, violations = replay_handoffs(folder, expected)
        result["handoffs"] = events
        faults.extend(violations)
        trips, last = cargo_journeys(folder, expected, commands)
        result["laden_journeys"] = trips
        if len(trips) != 4 or not all(trip["ok"] for trip in trips):
            faults.append("three_seat_journey_missing")
        result["raw_motion"] = raw_motion(folder, expected)
        if not all(item["ok"] for item in result["raw_motion"].values()):
            faults.append("raw_rotation_or_settling_missing")
        final = []
        for colour, ring in zip(task["batches"][0], task["staging_slots"][0]):
            base, upper = (last["items"][str(i)] for i in (colour, colour+6))
            low, high = base["world_m"], upper["world_m"]
            mark = (-1.125, (ring-2)*.15)
            aligned = (math.dist(low[:2], mark) <= .010 and math.dist(high[:2], mark) <= .010 and
                       math.dist(low[:2], high[:2]) <= .010 and abs(low[2]-.030) <= .0015 and
                       abs(high[2]-.090) <= .0015 and max(base["tilt_deg"],upper["tilt_deg"]) <= 3.)
            final.append(dict(colour=colour, ring=ring, lower=low, upper=high, ok=aligned))
        result["stacks_at_end"] = final
        if last["phase"] != "garage" or not all(stack["ok"] for stack in final):
            faults.append("final_stacks_or_garage_missing")
        result["stack_support"] = stack_settling(folder / "stack_trace.jsonl", task)
        if not result["stack_support"]["ok"]:
            faults.append("stack_contact_evidence_missing")
        result["ok"] = not faults
    except (OSError, TypeError, ValueError, IndexError, KeyError) as exc:
        faults.append(f"incomplete_evidence: {exc}")
    return result
