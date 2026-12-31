"""High-level event timeline for the LX-01 two-batch material ledger.

This module translates the frozen competition task plan into auditable events.
It does not drive hardware and intentionally keeps the embedded ledger as the
source of runtime safety decisions.
"""

from __future__ import annotations


class LedgerReplayError(ValueError):
    """Raised when an event timeline contradicts the task plan."""


def _strict_int(value):
    return isinstance(value, int) and not isinstance(value, bool)


def ledger_event_timeline(task):
    """Return the confirmed event sequence for a validated competition task."""
    if not isinstance(task, dict):
        raise LedgerReplayError("expected two task batches")
    groups = []
    for name in ("batches", "roughing_slots", "staging_slots"):
        value = task.get(name)
        if not isinstance(value, (list, tuple)) or len(value) != 2:
            raise LedgerReplayError(f"invalid task {name}")
        if any(not isinstance(batch, (list, tuple)) or len(batch) != 3
               for batch in value):
            raise LedgerReplayError("each batch must contain three items")
        groups.append(value)
    batches, roughing_groups, staging_groups = groups
    events = []
    sequence = 1
    for batch in range(2):
        order = batches[batch]
        roughing = roughing_groups[batch]
        staging = staging_groups[batch]
        if any(not _strict_int(color) or not 1 <= color <= 6 for color in order):
            raise LedgerReplayError("invalid task color")
        if any(not _strict_int(slot) or not 1 <= slot <= 3
               for slot in (*roughing, *staging)):
            raise LedgerReplayError("invalid task slot")
        if len(set(order)) != 3:
            raise LedgerReplayError("invalid task colors")
        if set(roughing) != {1, 2, 3} or set(staging) != {1, 2, 3}:
            raise LedgerReplayError("invalid task slot permutation")
    if set(batches[0]) != set(batches[1]):
        raise LedgerReplayError("task color sets differ")
    for batch in range(2):
        order = batches[batch]
        roughing = roughing_groups[batch]
        staging = staging_groups[batch]
        for item, color in enumerate(order):
            events.append({"sequence": sequence, "batch": batch, "item": item,
                           "color": color, "slot": 0, "type": "pick_confirmed"})
            sequence += 1
        for item, color in enumerate(order):
            events.append({"sequence": sequence, "batch": batch, "item": item,
                           "color": color, "slot": roughing[item], "type": "roughing_placed"})
            sequence += 1
        for item, color in enumerate(order):
            events.append({"sequence": sequence, "batch": batch, "item": item,
                           "color": color, "slot": roughing[item], "type": "roughing_recovered"})
            sequence += 1
        for item, color in enumerate(order):
            events.append({"sequence": sequence, "batch": batch, "item": item,
                           "color": color, "slot": staging[item], "type": "staged"})
            sequence += 1
    return events


def replay_ledger(task, events):
    """Validate an observed event list against the planned timeline.

    An explicit ``unknown`` event is a terminal safety result rather than a
    successful completion. All other mismatches are rejected with a stable
    reason suitable for logs and failure injection tests.
    """
    if not isinstance(events, (list, tuple)):
        raise LedgerReplayError("events_not_sequence")
    expected = ledger_event_timeline(task)
    last_sequence = 0
    for index, event in enumerate(events):
        if not isinstance(event, dict):
            raise LedgerReplayError("event_not_mapping")
        sequence = event.get("sequence")
        if (isinstance(sequence, bool) or not isinstance(sequence, int)
                or sequence <= last_sequence):
            raise LedgerReplayError("duplicate_or_old_sequence")
        for key in ("batch", "item", "color", "slot"):
            value = event.get(key)
            if key in event and (isinstance(value, bool) or not isinstance(value, int)):
                raise LedgerReplayError("unexpected_event")
        if event.get("type") == "unknown":
            return {"status": "unknown", "failed_index": index,
                    "sequence": sequence}
        if index >= len(expected):
            raise LedgerReplayError("event_after_complete")
        if event != expected[index]:
            raise LedgerReplayError("unexpected_event")
        last_sequence = sequence
    if len(events) != len(expected):
        return {"status": "incomplete", "confirmed": len(events),
                "expected": len(expected)}
    return {"status": "complete", "confirmed": len(expected)}


def handling_events_to_ledger(task, rows):
    """Translate high-level handling confirmations into ledger events.

    Route, perception and motion rows are deliberately ignored. Only explicit
    inventory confirmations advance the ledger. A failure row becomes a
    terminal unknown event so callers cannot mistake a partial run for success.
    """
    if not isinstance(rows, (list, tuple)):
        raise LedgerReplayError("rows_not_sequence")
    expected = ledger_event_timeline(task)
    events = []
    sequence = 1
    current_batch = 0
    staged = [0, 0]

    def append_event(batch, item, color, slot, kind):
        nonlocal sequence
        event = {"sequence": sequence, "batch": batch, "item": item,
                 "color": color, "slot": slot, "type": kind}
        if len(events) >= len(expected) or event != expected[len(events)]:
            raise LedgerReplayError("unexpected_event")
        events.append(event)
        sequence += 1

    for row in rows:
        if not isinstance(row, dict):
            raise LedgerReplayError("row_not_mapping")
        state = row.get("state", row.get("event"))
        if state in {"failure", "failed", "abort", "fault"} or row.get("failure"):
            events.append({"sequence": sequence, "batch": current_batch,
                           "item": 0, "color": 0, "slot": 0, "type": "unknown"})
            return events
        batch = row.get("batch", current_batch + 1)
        if (isinstance(batch, bool) or not isinstance(batch, int)
                or batch not in (1, 2)):
            continue
        batch -= 1
        order = task["batches"][batch]
        if batch != current_batch:
            continue
        if state == "batch_loaded":
            codes = row.get("codes")
            if (codes != order or not isinstance(codes, list)
                    or any(isinstance(code, bool) or not isinstance(code, int)
                           for code in codes)):
                continue
            for item, color in enumerate(order):
                append_event(batch, item, color, 0, "pick_confirmed")
        elif state == "roughing_confirmed":
            color, slot = row.get("code"), row.get("ring")
            if (isinstance(color, bool) or not isinstance(color, int)
                    or isinstance(slot, bool) or not isinstance(slot, int)
                    or color not in order):
                continue
            item = order.index(color)
            append_event(batch, item, color, slot, "roughing_placed")
        elif state == "batch_recovered":
            codes = row.get("codes")
            if codes != order:
                continue
            for item, color in enumerate(order):
                append_event(batch, item, color,
                             task["roughing_slots"][batch][item],
                             "roughing_recovered")
        elif state == "staging_confirmed":
            color, slot = row.get("code"), row.get("ring")
            if (isinstance(color, bool) or not isinstance(color, int)
                    or isinstance(slot, bool) or not isinstance(slot, int)
                    or color not in order):
                continue
            item = order.index(color)
            append_event(batch, item, color, slot, "staged")
            staged[batch] += 1
            if staged[batch] == 3 and batch == 0:
                current_batch = 1
    return events
