"""Replay the contact and position evidence at the roughing rings."""
from collections import deque
import json
import math
from pathlib import Path

from ..arena.layout import build_layout
from ..arena.model import load_config
from .lx01_release_audit import FINGERS, NEEDED, STEP_S, EPS_S, check_window, grip_transitions


def audit_roughing(folder, batch_index, order, rings, *, single_fixture=False):
    """Verify specified entity IDs, numbered marks, supported releases and actual lifts."""
    folder = Path(folder)
    marks = build_layout(load_config(verify_rule_hash=False)).roughing_placements
    if not 1 <= len(order) <= 3 or len(order) != len(rings) or len(set(rings)) != len(rings):
        raise ValueError("invalid roughing task")
    if any(type(n) is not int or n not in (1, 2, 3) for n in rings):
        raise ValueError("ring must be in 1..3")
    if len(set(order)) != len(order) or (single_fixture and len(order) != 1):
        raise ValueError("invalid piece identities")
    commands, _ = grip_transitions(folder)
    closes = {round(open_time, 6): closed for closed, open_time in commands}
    prefix = f"b{batch_index + 1}_rough"
    placements = {f"{prefix}_place_{slot}_touchdown": slot
                  for slot in range(1, len(order) + 1)}
    lifts = {f"{prefix}_recover_{slot}_from_floor_lift": slot
             for slot in range(1, len(order) + 1)}
    withdraws = {f"{prefix}_place_{slot}_withdraw": slot
                 for slot in range(1, len(order) + 1)}
    recent = deque(maxlen=NEEDED)
    place, lifted, faults = [], {}, set()
    settled_steps = [0] * len(order)
    rest_run = 0
    previous = -1.
    last_slot = 0
    run = 0
    with (folder / "mobile_trace.jsonl").open(encoding="utf8") as stream:
        for line in stream:
            row = json.loads(line)
            t = row["t"]
            if not math.isfinite(t) or t <= previous:
                raise ValueError("invalid roughing trace time")
            recent.append(row)
            phase = row["phase"]
            closed_at = closes.get(round(t, 6))
            if phase in placements and closed_at is not None:
                slot = placements[phase]
                ring = rings[slot - 1]
                item = order[slot - 1]
                checked = check_window(recent, closed_at, t, "floor")
                error = math.dist(row["material_world_m"][:2], marks[ring - 1])
                checked.update(slot=slot, piece_id=item, ring=ring, mark_error_m=error)
                if error > .010 or not math.isfinite(error):
                    faults.add("wrong_ring")
                if checked["violations"]:
                    faults.add("unsupported_release")
                if not single_fixture and any(x.get("material_id") != item for x in recent):
                    faults.add("wrong_piece_at_release")
                place.append(checked)
            withdrawn = withdraws.get(phase, 0)
            if withdrawn:
                mark = marks[rings[withdrawn-1] - 1]
                xyz = row["material_world_m"]
                resting = (set(row["material_contacts"]) == {"floor"} and abs(xyz[2] - .030) <= .001
                           and math.dist(xyz[:2], mark) <= .010
                           and (single_fixture or row.get("material_id") == order[withdrawn-1]))
                rest_run = rest_run + 1 if resting and abs(t - previous - STEP_S) < EPS_S else int(resting)
                settled_steps[withdrawn-1] = max(settled_steps[withdrawn-1], rest_run)
            else:
                rest_run = 0
            slot = lifts.get(phase, 0)
            if slot:
                if len(place) != len(order):
                    faults.add("lift_before_all_roughing_placements")
                gap = row["material_world_m"][2] - .030
                correct = single_fixture or row.get("material_id") == order[slot - 1]
                valid = correct and set(row["material_contacts"]) == FINGERS and gap >= .035
                if valid:
                    run = run + 1 if last_slot == slot and abs(t - previous - STEP_S) < EPS_S else 1
                    stats = lifted.setdefault(slot, {"ring": rings[slot-1], "piece_id": order[slot-1],
                                                     "longest_steps": 0, "peak_bottom_m": 0.})
                    stats["longest_steps"] = max(stats["longest_steps"], run)
                    stats["peak_bottom_m"] = max(stats["peak_bottom_m"], gap)
                else:
                    run = 0
            else:
                run = 0
            previous, last_slot = t, slot
    if [p["slot"] for p in place] != list(range(1, len(order) + 1)):
        faults.add("missing_or_disordered_roughing_release")
    if any(steps < 50 for steps in settled_steps):
        faults.add("missing_unsupported_ring_rest")
    if list(lifted) != list(range(1, len(order) + 1)) or any(s["longest_steps"] < 50 for s in lifted.values()):
        faults.add("missing_or_disordered_suspended_roughing_pick")
    return {"ok": not faults, "violations": sorted(faults), "placements": place,
            "longest_floor_only_steps": settled_steps, "ground_lifts": lifted}
