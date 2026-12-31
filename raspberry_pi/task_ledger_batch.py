"""Read-only batch audit for historical LX-01 task logs.

The batch auditor deliberately treats a result file as evidence, not as an
authority.  Only explicit inventory confirmations are converted to ledger
events; top-level ``status``/``ok`` fields never make a run complete by
themselves.  The module does not rewrite source logs or emit hardware frames.
"""

from __future__ import annotations

import argparse
import json
import math
import re
from pathlib import Path
from typing import Iterable

from .task_ledger import LedgerReplayError, ledger_event_timeline, replay_ledger
from .task_plan import competition_task


_TASK_RE = re.compile(r"^[1-6]{3}\+[1-3]{3}\+[1-6]{3}\+[1-3]{3}$")
_CONFIRMATION_STATES = {
    "batch_loaded",
    "roughing_confirmed",
    "batch_recovered",
    "staging_confirmed",
}
_FAILURE_STATES = {
    "failure", "failed", "task_failed", "task_error", "runner_failed",
    "abort", "aborted", "fault", "unknown",
}


def _task_code(value):
    if isinstance(value, str) and _TASK_RE.fullmatch(value):
        return value
    return None


def _find_task_code(value):
    """Find a task code only in known task-bearing fields."""
    if not isinstance(value, dict):
        return None
    for key in ("task_code", "task", "text"):
        code = _task_code(value.get(key))
        if code:
            return code
    observed = value.get("observed_task")
    if isinstance(observed, dict):
        code = _task_code(observed.get("text"))
        if code:
            return code
    report = value.get("report")
    if isinstance(report, dict):
        code = _task_code(report.get("task"))
        if code:
            return code
    # Webots handling_result.json keeps the observed task on the explicit
    # task-confirmation event rather than repeating it at the top level.
    events = value.get("events")
    if isinstance(events, list):
        for row in events:
            if not isinstance(row, dict) or row.get("state") != "task_confirmed":
                continue
            observation = row.get("observation")
            if isinstance(observation, dict):
                code = _task_code(observation.get("text"))
                if code:
                    return code
    return None


def _failure_reason(value):
    if not isinstance(value, dict):
        return None
    status = value.get("status", value.get("state"))
    if isinstance(status, str) and status.lower() in _FAILURE_STATES:
        return str(value.get("reason") or value.get("failure") or value.get("error") or status)
    replay_status = value.get("replay_status")
    if isinstance(replay_status, str) and replay_status.lower() in _FAILURE_STATES:
        return str(value.get("error") or value.get("reason") or replay_status)
    # A successful summary may carry an informational ``reason``.  Do not
    # turn that field into a failure unless the status itself is terminal or
    # the dedicated failure/error fields are populated.
    for key in ("failure", "error"):
        reason = value.get(key)
        if reason not in (None, "", False):
            return str(reason)
    return None


def _piece_colour(piece):
    if isinstance(piece, bool) or not isinstance(piece, int):
        return None
    if 1 <= piece <= 6:
        return piece
    if 7 <= piece <= 12:
        return piece - 6
    return None


def _legacy_display_events(task, frames):
    """Convert explicit task-display confirmations to ledger events.

    The display stream is used only when it names the physical confirmation
    stage.  Its piece number is retained as a colour observation; it is not
    treated as proof of a successful run.
    """
    events = []
    counts = {"raw_pick": 0, "rough_place": 0, "rough_pick": 0, "staging_place": 0}
    stage_map = {
        "raw_pick": "pick_confirmed",
        "rough_place": "roughing_placed",
        "rough_pick": "roughing_recovered",
        "staging_place": "staged",
    }
    for frame in frames:
        if not isinstance(frame, dict):
            continue
        kind = frame.get("event")
        if kind not in stage_map:
            continue
        number = counts[kind]
        counts[kind] += 1
        batch, item = divmod(number, 3)
        if batch > 1:
            batch = 1
        piece = frame.get("piece")
        colour = _piece_colour(piece)
        if colour is None:
            colour = 0
        order = task["batches"][batch]
        slots = task["roughing_slots"][batch]
        if kind == "staging_place":
            slots = task["staging_slots"][batch]
        slot = slots[item] if item < len(slots) else 0
        events.append({
            "sequence": len(events) + 1,
            "batch": batch,
            "item": item,
            "color": colour,
            "slot": 0 if kind == "raw_pick" else slot,
            "type": stage_map[kind],
        })
    return events


def _strict_confirmation_events(task, rows):
    """Convert high-level rows without silently dropping contradictions."""
    events = []
    current_batch = 0
    stage_counts = {"pick_confirmed": 0, "roughing_placed": 0,
                    "roughing_recovered": 0, "staged": 0}

    def append(batch, item, colour, slot, kind):
        events.append({"sequence": len(events) + 1, "batch": batch,
                       "item": item, "color": colour, "slot": slot,
                       "type": kind})

    for row in rows:
        if not isinstance(row, dict):
            continue
        state = row.get("state", row.get("event"))
        if state in _FAILURE_STATES or row.get("failure"):
            events.append({"sequence": len(events) + 1, "batch": current_batch,
                           "item": 0, "color": 0, "slot": 0, "type": "unknown"})
            break
        if state not in _CONFIRMATION_STATES:
            continue
        raw_batch = row.get("batch", current_batch + 1)
        if (isinstance(raw_batch, bool) or not isinstance(raw_batch, int)
                or raw_batch not in (1, 2)):
            raise LedgerReplayError("invalid_confirmation_batch")
        batch = raw_batch - 1
        if state == "batch_loaded":
            codes = row.get("codes")
            if not isinstance(codes, list) or len(codes) != 3:
                raise LedgerReplayError("missing_confirmation_field:codes")
            for item, colour in enumerate(codes):
                append(batch, item, colour, 0, "pick_confirmed")
            stage_counts["pick_confirmed"] += 3
        elif state == "batch_recovered":
            codes = row.get("codes")
            if not isinstance(codes, list) or len(codes) != 3:
                raise LedgerReplayError("missing_confirmation_field:codes")
            for item, colour in enumerate(codes):
                slot = task["roughing_slots"][batch][item]
                append(batch, item, colour, slot, "roughing_recovered")
            stage_counts["roughing_recovered"] += 3
        else:
            colour = row.get("code")
            if "code" not in row or "ring" not in row:
                raise LedgerReplayError("missing_confirmation_field:code_or_ring")
            order = task["batches"][batch]
            item = order.index(colour) if colour in order else 0
            if state == "roughing_confirmed":
                kind = "roughing_placed"
                slot = row.get("ring")
            else:
                kind = "staged"
                slot = row.get("ring")
            append(batch, item, colour, slot, kind)
            stage_counts[kind] += 1
        if state == "staging_confirmed" and stage_counts["staged"] >= 3 and batch == 0:
            current_batch = 1
    return events


def _replay_confirmation_events(task, rows):
    """Convert the verified replay report into the frozen ledger order.

    Replay reports are emitted per material (pick, rough, recover, staging),
    while the ledger is grouped by stage.  Only rows with an empty ``missing``
    list and a non-null ``verified_s`` are evidence.  Missing rows stop the
    confirmed prefix; they never get promoted to success.
    """
    candidates = {}
    for row in rows:
        if not isinstance(row, dict):
            continue
        raw_batch = row.get("batch")
        colour = row.get("colour")
        if (isinstance(raw_batch, bool) or not isinstance(raw_batch, int)
                or raw_batch not in (1, 2)):
            raise LedgerReplayError("invalid_replay_batch")
        if isinstance(colour, bool) or not isinstance(colour, int) or not 1 <= colour <= 6:
            raise LedgerReplayError("invalid_replay_colour")
        batch = raw_batch - 1
        order = task["batches"][batch]
        if colour not in order:
            raise LedgerReplayError("replay_colour_not_in_task")
        item = order.index(colour)
        material_id = row.get("material_id")
        expected_material_id = colour + 6 * batch
        if (isinstance(material_id, bool)
                or not isinstance(material_id, int)
                or material_id != expected_material_id):
            raise LedgerReplayError("replay_material_id_mismatch")
        source = row.get("source")
        station = row.get("station")
        if source == "raw_table" and station == "tray":
            kind = "pick_confirmed"
            expected_slot = 0
            observed_slot = row.get("slot")
            if (observed_slot is not None
                    and (isinstance(observed_slot, bool)
                         or not isinstance(observed_slot, int)
                         or observed_slot != item)):
                raise LedgerReplayError("replay_source_slot_mismatch")
            observed_slot = None
        elif source == "tray" and station == "rough":
            kind = "roughing_placed"
            expected_slot = task["roughing_slots"][batch][item]
            source_slot = row.get("slot")
            if (source_slot is not None
                    and (isinstance(source_slot, bool)
                         or not isinstance(source_slot, int)
                         or source_slot != item)):
                raise LedgerReplayError("replay_source_slot_mismatch")
            observed_slot = row.get("target_number")
            if isinstance(observed_slot, bool) or not isinstance(observed_slot, int):
                raise LedgerReplayError("missing_replay_target_slot")
            if observed_slot != expected_slot:
                raise LedgerReplayError("replay_target_slot_mismatch")
        elif source == "floor" and station == "tray":
            kind = "roughing_recovered"
            expected_slot = task["roughing_slots"][batch][item]
            observed_slot = row.get("slot")
            if (observed_slot is not None
                    and (isinstance(observed_slot, bool)
                         or not isinstance(observed_slot, int)
                         or observed_slot != item)):
                raise LedgerReplayError("replay_source_slot_mismatch")
            observed_slot = None
        elif source == "tray" and station == "staging":
            kind = "staged"
            expected_slot = task["staging_slots"][batch][item]
            source_slot = row.get("slot")
            if (source_slot is not None
                    and (isinstance(source_slot, bool)
                         or not isinstance(source_slot, int)
                         or source_slot != item)):
                raise LedgerReplayError("replay_source_slot_mismatch")
            observed_slot = row.get("target_number")
            if isinstance(observed_slot, bool) or not isinstance(observed_slot, int):
                raise LedgerReplayError("missing_replay_target_slot")
            if observed_slot != expected_slot:
                raise LedgerReplayError("replay_target_slot_mismatch")
        else:
            continue
        missing = row.get("missing")
        verified_s = row.get("verified_s")
        if (verified_s is not None
                and (isinstance(verified_s, bool)
                     or not isinstance(verified_s, (int, float))
                     or not math.isfinite(float(verified_s)))):
            raise LedgerReplayError("invalid_replay_verified_time")
        confirmed = isinstance(missing, list) and not missing and verified_s is not None
        key = (batch, item, kind)
        if key in candidates:
            raise LedgerReplayError("duplicate_replay_event")
        candidates[key] = {
            "confirmed": confirmed,
            "observed_slot": observed_slot,
            "expected_slot": expected_slot,
            "colour": colour,
        }

    events = []
    for expected in ledger_event_timeline(task):
        key = (expected["batch"], expected["item"], expected["type"])
        candidate = candidates.get(key)
        if candidate is None or not candidate["confirmed"]:
            break
        if candidate["colour"] != expected["color"]:
            raise LedgerReplayError("replay_colour_mismatch")
        if candidate["observed_slot"] not in (None, expected["slot"], candidate["expected_slot"]):
            raise LedgerReplayError("replay_slot_mismatch")
        events.append(expected)
    return events


def _first_missing_event(task, events):
    """Describe the next ledger event after a confirmed prefix.

    This is diagnostic metadata only. It is derived from the frozen task
    timeline and never promotes an unconfirmed event to success.
    """
    expected = ledger_event_timeline(task)
    if len(events) >= len(expected):
        return None
    event = expected[len(events)]
    return {
        "sequence": event["sequence"],
        "batch": event["batch"] + 1,
        "item": event["item"],
        "color": event["color"],
        "slot": event["slot"],
        "type": event["type"],
    }


def _first_missing_key(event):
    """Return a stable, compact key for aggregate gap counts."""
    if not isinstance(event, dict):
        return None
    required = ("batch", "item", "color", "slot", "type")
    if any(key not in event for key in required):
        return None
    return (f"batch{event['batch']}/item{event['item']}/color{event['color']}"
            f"/slot{event['slot']}/{event['type']}")


def _replay_error_context(task, rows, reason):
    """Return safe location metadata for a replay schema error."""
    if reason not in {"missing_replay_target_slot", "replay_target_slot_mismatch",
                      "replay_source_slot_mismatch", "replay_material_id_mismatch",
                      "invalid_replay_verified_time"}:
        return None
    for index, row in enumerate(rows):
        if not isinstance(row, dict):
            continue
        source = row.get("source")
        station = row.get("station")
        if reason == "invalid_replay_verified_time":
            raw_batch = row.get("batch")
            colour = row.get("colour")
            verified_s = row.get("verified_s")
            if not isinstance(raw_batch, int) or raw_batch not in (1, 2):
                continue
            if isinstance(colour, bool) or not isinstance(colour, int):
                continue
            if colour not in task["batches"][raw_batch - 1]:
                continue
            if (verified_s is None
                    or (not isinstance(verified_s, bool)
                        and isinstance(verified_s, (int, float))
                        and math.isfinite(float(verified_s)))):
                continue
            return {
                "row_index": index,
                "batch": raw_batch,
                "item": task["batches"][raw_batch - 1].index(colour),
                "color": colour,
                "station": station,
                "observed_verified_s": verified_s,
            }
        if reason == "replay_material_id_mismatch":
            raw_batch = row.get("batch")
            colour = row.get("colour")
            if not isinstance(raw_batch, int) or raw_batch not in (1, 2):
                continue
            if isinstance(colour, bool) or not isinstance(colour, int):
                continue
            order = task["batches"][raw_batch - 1]
            if colour not in order:
                continue
            expected_material_id = colour + 6 * (raw_batch - 1)
            observed_material_id = row.get("material_id")
            if (isinstance(observed_material_id, int)
                    and not isinstance(observed_material_id, bool)
                    and observed_material_id == expected_material_id):
                continue
            return {
                "row_index": index,
                "batch": raw_batch,
                "item": order.index(colour),
                "color": colour,
                "station": station,
                "expected_material_id": expected_material_id,
                "observed_material_id": observed_material_id,
            }
        if source != "tray" or station not in {"rough", "staging"}:
            continue
        has_target = (isinstance(row.get("target_number"), int)
                      and not isinstance(row.get("target_number"), bool))
        if reason == "missing_replay_target_slot" and has_target:
            continue
        if reason == "replay_target_slot_mismatch" and not has_target:
            continue
        raw_batch = row.get("batch")
        colour = row.get("colour")
        if not isinstance(raw_batch, int) or raw_batch not in (1, 2):
            continue
        if isinstance(colour, bool) or not isinstance(colour, int):
            continue
        order = task["batches"][raw_batch - 1]
        if colour not in order:
            continue
        item = order.index(colour)
        if reason == "replay_source_slot_mismatch":
            observed_source_slot = row.get("slot")
            if observed_source_slot is None or (
                    not isinstance(observed_source_slot, int)
                    or isinstance(observed_source_slot, bool)):
                return {
                    "row_index": index,
                    "batch": raw_batch,
                    "item": item,
                    "color": colour,
                    "station": station,
                    "expected_source_slot": item,
                    "observed_source_slot": observed_source_slot,
                }
            if observed_source_slot != item:
                return {
                    "row_index": index,
                    "batch": raw_batch,
                    "item": item,
                    "color": colour,
                    "station": station,
                    "expected_source_slot": item,
                    "observed_source_slot": observed_source_slot,
                }
            continue
        group = "roughing_slots" if station == "rough" else "staging_slots"
        expected_slot = task[group][raw_batch - 1][item]
        if reason == "replay_target_slot_mismatch" \
                and row.get("target_number") == expected_slot:
            continue
        return {
            "row_index": index,
            "batch": raw_batch,
            "item": item,
            "color": colour,
            "station": station,
            "expected_slot": expected_slot,
        }
    return None


def _records_from_payload(payload):
    """Return task code, confirmation rows, and source failure evidence."""
    if isinstance(payload, list):
        return None, payload, None, None
    if not isinstance(payload, dict):
        return None, None, None, "payload_not_mapping"
    code = _find_task_code(payload)
    display = payload.get("display_frames")
    events = payload.get("events")
    report = payload.get("report")
    if isinstance(display, list):
        rows = ("display", display)
    elif isinstance(report, dict) and isinstance(report.get("events"), list):
        rows = ("replay", report["events"])
    elif isinstance(events, list):
        rows = ("rows", events)
    else:
        rows = None
    return code, rows, _failure_reason(payload), None


def audit_payload(payload, source="<memory>"):
    """Audit one decoded JSON payload and return a stable summary mapping."""
    code, records, failure, parse_error = _records_from_payload(payload)
    base = {"source": str(source), "task_code": code, "confirmation_events": 0,
            "expected_events": 24}
    if parse_error:
        return {**base, "status": "invalid", "reason": parse_error}
    if not code:
        return {**base, "status": "invalid", "reason": "missing_task_code"}
    try:
        task = competition_task(code)
    except (TypeError, ValueError) as exc:
        return {**base, "status": "invalid", "reason": f"invalid_task_code:{exc}"}
    if records is None:
        return {**base, "status": "invalid", "reason": "missing_events"}
    kind, rows = records
    try:
        if kind == "display":
            events = _legacy_display_events(task, rows)
        elif kind == "replay":
            events = _replay_confirmation_events(task, rows)
        else:
            events = _strict_confirmation_events(task, rows)
    except LedgerReplayError as exc:
        reason = str(exc)
        context = _replay_error_context(task, rows, reason) if kind == "replay" else None
        result = {**base, "status": "invalid", "reason": reason}
        if context is not None:
            result["invalid_event"] = context
        return result
    # An inline failure terminates replay but does not confirm the next handoff.
    confirmed = events[:-1] if events and events[-1]['type'] == 'unknown' else events
    base["confirmation_events"] = len(confirmed)
    first_missing = _first_missing_event(task, confirmed)
    if first_missing is not None:
        base["first_missing"] = first_missing
    if failure:
        # Preserve partial confirmations while making the terminal result safe.
        events.append({"sequence": len(events) + 1, "batch": 0,
                       "item": 0, "color": 0, "slot": 0, "type": "unknown"})
    try:
        replay = replay_ledger(task, events)
    except LedgerReplayError as exc:
        return {**base, "status": "invalid", "reason": str(exc)}
    if replay["status"] == "complete":
        return {**base, "status": "complete", "reason": "all_ledger_events_confirmed"}
    if replay["status"] == "unknown":
        return {**base, "status": "unknown", "reason": failure or "explicit_unknown"}
    return {**base, "status": "incomplete",
            "reason": f"confirmed_{replay['confirmed']}_of_{replay['expected']}"}


def _read_jsonl(path):
    rows = []
    task_code = None
    try:
        for line_number, line in enumerate(path.read_text(encoding="utf-8").splitlines(), 1):
            if not line.strip():
                continue
            try:
                row = json.loads(line)
            except json.JSONDecodeError as exc:
                return None, None, f"invalid_jsonl_line_{line_number}:{exc.msg}"
            if not isinstance(row, dict):
                return None, None, f"jsonl_line_{line_number}_not_mapping"
            task_code = task_code or _find_task_code(row)
            rows.append(row)
    except OSError as exc:
        return None, None, f"read_error:{exc}"
    return task_code, rows, None


def audit_file(path):
    """Audit a ``result.json`` or JSONL file without modifying it."""
    path = Path(path)
    if path.suffix.lower() == ".jsonl":
        code, rows, error = _read_jsonl(path)
        if error:
            return {"source": str(path), "task_code": code,
                    "confirmation_events": 0, "expected_events": 24,
                    "status": "invalid", "reason": error}
        payload = {"task_code": code, "events": rows}
    else:
        try:
            payload = json.loads(path.read_text(encoding="utf-8"))
        except (OSError, json.JSONDecodeError) as exc:
            return {"source": str(path), "task_code": None,
                    "confirmation_events": 0, "expected_events": 24,
                    "status": "invalid", "reason": f"invalid_json:{exc}"}
    return audit_payload(payload, source=path)


def _inventory_records(run):
    """Return explicit inventory confirmations from a runs.json entry.

    ``runs.json`` files commonly contain a generic motion ``events`` list.
    That list is not inventory evidence unless it actually names one of the
    confirmation stages.  Dedicated ``inventory_events``/``confirmations``
    fields are preferred and remain unambiguous.
    """
    for key in ("inventory_events", "confirmations", "confirmation_events"):
        value = run.get(key)
        if isinstance(value, list):
            return value
    events = run.get("events")
    if isinstance(events, list) and any(
        isinstance(row, dict)
        and (row.get("state", row.get("event")) in _CONFIRMATION_STATES
             or row.get("event") in {"raw_pick", "rough_place", "rough_pick", "staging_place"})
        for row in events
    ):
        return events
    display = run.get("display_frames")
    if isinstance(display, list):
        return ("display", display)
    return None


def _runs_entry_summary(run, source, index):
    """Audit one ``runs.json`` item while retaining review metadata."""
    if not isinstance(run, dict):
        return {"source": str(source), "index": index, "task_code": None,
                "confirmation_events": 0, "expected_events": 24,
                "status": "invalid", "reason": "run_not_mapping"}

    # Keep the original scalar and structured fields available for manual
    # review.  The source path and array index identify the audit record.
    summary = dict(run)
    summary["source"] = str(source)
    summary["index"] = index
    if "source" in run and run["source"] != str(source):
        summary["reported_source"] = run["source"]
    raw_code = run.get("task_code")
    raw_read = run.get("task_read")
    code = _task_code(raw_code) or _task_code(raw_read)
    summary["task_code"] = code
    summary["confirmation_events"] = 0
    summary["expected_events"] = 24
    if not code:
        summary.update(status="invalid", reason="missing_task_code")
        return summary
    if raw_code not in (None, "") and _task_code(raw_code) is None:
        summary.update(status="invalid", reason="invalid_task_code")
        return summary
    if raw_read not in (None, ""):
        if _task_code(raw_read) is None:
            summary.update(status="invalid", reason="invalid_task_read")
            return summary
        if _task_code(raw_code) and _task_code(raw_code) != _task_code(raw_read):
            summary.update(status="invalid", reason="task_code_mismatch")
            return summary
    try:
        task = competition_task(code)
    except (TypeError, ValueError) as exc:
        summary.update(status="invalid", reason=f"invalid_task_code:{exc}")
        return summary

    records = _inventory_records(run)
    failure = _failure_reason(run)
    if not failure:
        for key in ("state", "runner", "failed_state"):
            value = run.get(key)
            if isinstance(value, str) and value.lower() in _FAILURE_STATES:
                failure = str(run.get("failure") or run.get("reason") or value)
                break
    if records is None:
        if failure:
            summary.update(status="unknown", reason=failure)
        else:
            summary.update(status="invalid", reason="summary_only_no_inventory_events")
        return summary

    if isinstance(records, tuple):
        kind, rows = records
    else:
        kind, rows = "rows", records
    if (isinstance(rows, list) and rows and
            all(isinstance(row, dict) and row.get("type") in {
                "pick_confirmed", "roughing_placed", "roughing_recovered", "staged"
            } and "sequence" in row for row in rows)):
        try:
            replay = replay_ledger(task, rows)
        except LedgerReplayError as exc:
            summary.update(status="invalid", reason=str(exc))
            return summary
        summary["confirmation_events"] = len(rows)
        first_missing = _first_missing_event(task, rows)
        if first_missing is not None:
            summary["first_missing"] = first_missing
        if failure:
            summary.update(status="unknown", reason=failure)
        elif replay["status"] == "complete":
            summary.update(status="complete", reason="all_ledger_events_confirmed")
        elif replay["status"] == "incomplete":
            summary.update(status="incomplete",
                           reason=f"confirmed_{replay['confirmed']}_of_{replay['expected']}")
        else:
            summary.update(status="unknown", reason="explicit_unknown")
        return summary
    payload = {"task_code": code,
               "status": run.get("status") or run.get("state") or run.get("runner"),
               "reason": run.get("reason"), "failure": failure,
               "events": rows}
    if kind == "display":
        payload = {"observed_task": {"text": code}, "display_frames": rows,
                   "status": run.get("status") or run.get("state") or run.get("runner"),
                   "reason": run.get("reason"), "failure": failure}
    audited = audit_payload(payload, source=source)
    # ``audit_payload`` counts explicit confirmation rows; preserve all run
    # metadata while taking its conservative status/reason decision.
    summary.update({key: audited[key] for key in
                    ("confirmation_events", "expected_events", "status", "reason")})
    if "first_missing" in audited:
        summary["first_missing"] = audited["first_missing"]
    return summary


def audit_runs_file(path):
    """Audit each entry in a ``runs.json`` array without modifying it."""
    path = Path(path)
    try:
        payload = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError) as exc:
        return [{"source": str(path), "index": None, "task_code": None,
                 "confirmation_events": 0, "expected_events": 24,
                 "status": "invalid", "reason": f"invalid_json:{exc}"}]
    if isinstance(payload, list):
        runs = payload
    elif isinstance(payload, dict) and isinstance(payload.get("runs"), list):
        runs = payload["runs"]
    else:
        return [{"source": str(path), "index": None, "task_code": None,
                 "confirmation_events": 0, "expected_events": 24,
                 "status": "invalid", "reason": "missing_runs_array"}]
    return [_runs_entry_summary(run, path, index)
            for index, run in enumerate(runs)]


def _is_replay_json(path):
    try:
        payload = json.loads(Path(path).read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError):
        return False
    return (isinstance(payload, dict)
            and isinstance(payload.get("report"), dict)
            and isinstance(payload["report"].get("events"), list))


def discover_sources(paths: Iterable[str | Path], include_runs_json=False,
                     include_replay_json=False, include_handling_json=False,
                     handling_only=False, replay_only=False):
    """Recursively find result JSON and JSONL sources in stable order."""
    found = set()
    for value in paths:
        path = Path(value)
        if path.is_file() and handling_only:
            if include_handling_json and path.name == "handling_result.json":
                found.add(path)
            continue
        if path.is_file() and replay_only:
            if include_replay_json and path.suffix.lower() == ".json" \
                    and _is_replay_json(path):
                found.add(path)
            continue
        if path.is_file() and (path.name == "result.json" or path.suffix.lower() == ".jsonl"):
            found.add(path)
        elif path.is_file() and include_runs_json and path.name == "runs.json":
            found.add(path)
        elif path.is_file() and include_handling_json and path.name == "handling_result.json":
            found.add(path)
        elif path.is_file() and include_replay_json and path.suffix.lower() == ".json" \
                and _is_replay_json(path):
            found.add(path)
        elif path.is_dir():
            if handling_only:
                if include_handling_json:
                    found.update(path.rglob("handling_result.json"))
                continue
            if replay_only:
                if include_replay_json:
                    found.update(path for path in path.rglob("*.json")
                                 if _is_replay_json(path))
                continue
            found.update(path.rglob("result.json"))
            found.update(path.rglob("*.jsonl"))
            if include_runs_json:
                found.update(path.rglob("runs.json"))
            if include_handling_json:
                found.update(path.rglob("handling_result.json"))
            if include_replay_json:
                found.update(path for path in path.rglob("*.json")
                             if path.name != "result.json" and _is_replay_json(path))
    return sorted(found, key=lambda item: str(item).lower())


def audit_paths(paths: Iterable[str | Path], include_runs_json=False,
                include_replay_json=False, include_handling_json=False,
                handling_only=False, replay_only=False):
    results = []
    for path in discover_sources(paths, include_runs_json=include_runs_json,
                                 include_replay_json=include_replay_json,
                                 include_handling_json=include_handling_json,
                                 handling_only=handling_only,
                                 replay_only=replay_only):
        if path.name == "runs.json":
            results.extend(audit_runs_file(path))
        else:
            results.append(audit_file(path))
    return results


def summarize_results(results):
    """Aggregate audit rows without changing any per-source verdicts."""
    by_status = {}
    by_reason = {}
    by_first_missing = {}
    by_task = {}
    confirmation_events = 0
    expected_events = 0
    for row in results:
        if not isinstance(row, dict):
            continue
        status = row.get("status") or "invalid"
        by_status[status] = by_status.get(status, 0) + 1
        reason = row.get("reason") or "unspecified"
        by_reason[reason] = by_reason.get(reason, 0) + 1
        missing_key = _first_missing_key(row.get("first_missing"))
        if missing_key:
            by_first_missing[missing_key] = by_first_missing.get(missing_key, 0) + 1
        confirmed = row.get("confirmation_events")
        expected = row.get("expected_events")
        if isinstance(confirmed, int) and not isinstance(confirmed, bool):
            confirmation_events += confirmed
        if isinstance(expected, int) and not isinstance(expected, bool):
            expected_events += expected
        code = row.get("task_code")
        if not code:
            continue
        task = by_task.setdefault(code, {
            "total": 0, "by_status": {}, "confirmation_events": 0,
            "expected_events": 0, "by_first_missing": {},
        })
        task["total"] += 1
        task_status = task["by_status"]
        task_status[status] = task_status.get(status, 0) + 1
        if missing_key:
            task_gaps = task["by_first_missing"]
            task_gaps[missing_key] = task_gaps.get(missing_key, 0) + 1
        if isinstance(confirmed, int) and not isinstance(confirmed, bool):
            task["confirmation_events"] += confirmed
        if isinstance(expected, int) and not isinstance(expected, bool):
            task["expected_events"] += expected
    for task in by_task.values():
        task["unconfirmed_events"] = max(
            0, task["expected_events"] - task["confirmation_events"])
    return {"total": len(results), "by_status": by_status, "by_reason": by_reason,
            "by_first_missing": by_first_missing,
            "by_task": by_task,
            "confirmation_events": confirmation_events,
            "expected_events": expected_events,
            "unconfirmed_events": max(0, expected_events - confirmation_events)}


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("paths", nargs="+", type=Path)
    parser.add_argument("--include-runs-json", action="store_true",
                        help="also audit runs.json summaries")
    parser.add_argument("--include-replay-json", action="store_true",
                        help="also audit JSON files with report.events replay data")
    parser.add_argument("--include-handling-json", action="store_true",
                        help="also audit Webots handling_result.json confirmation events")
    parser.add_argument("--summary", action="store_true",
                        help="also print aggregate counts by status and task code")
    parser.add_argument("--handling-only", action="store_true",
                        help="with --include-handling-json, scan only handling_result.json")
    parser.add_argument("--replay-only", action="store_true",
                        help="with --include-replay-json, scan only report.events JSON")
    args = parser.parse_args(argv)
    if args.handling_only and args.replay_only:
        parser.error("--handling-only and --replay-only are mutually exclusive")
    if args.handling_only and not args.include_handling_json:
        parser.error("--handling-only requires --include-handling-json")
    if args.replay_only and not args.include_replay_json:
        parser.error("--replay-only requires --include-replay-json")
    runs = audit_paths(args.paths,
                       include_runs_json=args.include_runs_json,
                       include_replay_json=args.include_replay_json,
                       include_handling_json=args.include_handling_json,
                       handling_only=args.handling_only,
                       replay_only=args.replay_only)
    result = {"runs": runs}
    if args.summary:
        result["summary"] = summarize_results(runs)
    print(json.dumps(result, ensure_ascii=False, indent=2, sort_keys=True))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
