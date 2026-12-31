"""Measure the three free workpieces in the real tray during the loaded trip."""
import json
import math
from pathlib import Path

from .lx01_pick import SEATS
from .lx01_release_audit import grip_transitions


def audit_cargo(folder, order, release):
    """Check positions from the third tray opening to the first retrieval closure."""
    folder = Path(folder)
    if len(order) != 3 or len(set(order)) != 3:
        raise ValueError("Expected three distinct physical cargo items")
    report = {"ok": False, "order": list(order), "violations": [], "samples": 0}
    failures = report["violations"]
    handoffs = release["releases"][:3]
    if len(handoffs) != 3 or any(h["violations"] or h["material_code"] != code or h["expected_support"] != "tray"
                                 for code, h in zip(order, handoffs)):
        failures.append("three_supported_tray_placements_unproven")
        return report
    commands, pending_close = grip_transitions(folder)
    start = commands[2][1]
    end = commands[3][0] if len(commands) >= 4 else pending_close
    if end is None or end <= start:
        failures.append("missing_retrieval")
        return report
    peak = [0.] * 3
    max_tilt = [0.] * 3
    max_drift = [0.] * 3
    first_pos = {}
    last_t = start
    previous = first_body = None
    path_m = 0.
    max_gap = 0.
    with (folder / "cargo_trace.jsonl").open(encoding="utf8") as stream:
        for line in stream:
            row = json.loads(line)
            t = row["t"]
            if not math.isfinite(t):
                raise ValueError("nonfinite cargo trace timestamp")
            if not start <= t <= end:
                continue
            if t < last_t or (previous is not None and t == last_t):
                raise ValueError("nonmonotonic cargo trace")
            max_gap = max(max_gap, t - last_t)
            last_t = t
            body = row["body_world_m"][:2]
            if len(body) != 2 or not all(map(math.isfinite, body)):
                raise ValueError("invalid cargo carrier pose")
            if previous is None:
                first_body = body
            else:
                path_m += math.dist(previous, body)
            previous = body
            for slot, code in enumerate(order):
                item = row["items"][str(code)]
                pos, tilt = item["in_tray_m"], item["tilt_deg"]
                if len(pos) != 3 or not all(map(math.isfinite, (*pos, tilt))) or not 0 <= tilt <= 180:
                    raise ValueError("invalid workpiece pose")
                target = (*SEATS[slot], .033)
                peak[slot] = max(peak[slot], math.dist(target, pos))
                max_drift[slot] = max(max_drift[slot], math.dist(first_pos.setdefault(code, pos), pos))
                max_tilt[slot] = max(max_tilt[slot], tilt)
            report["samples"] += 1
    max_gap = max(max_gap, end - last_t)
    report.update(start_s=start, end_s=end, max_sample_gap_s=max_gap, travel_m=path_m,
                  first_body_xy=first_body, last_body_xy=previous, peak_seat_offset_m=peak,
                  max_relative_drift_m=max_drift, max_tilt_deg=max_tilt)
    if max_gap > .064001 or previous is None:
        failures.append("missing_loaded_motion_samples")
    if previous is None or math.dist(first_body, previous) < .5:
        failures.append("loaded_transfer_unproven")
    # Same 4 mm seated displacement limit as the physical single-item run.
    if max(peak) > .004:
        failures.append("material_left_assigned_seat")
    report["ok"] = not failures
    return report
