"""High-level material handling order shared by the Pi and the simulation."""

from .task_ledger import handling_events_to_ledger, replay_ledger
from .task_plan import competition_task


def perform_batch(robot, order, roughing_slots, staging_slots, *, event_sink=None,
                  batch_index=0):
    """Execute one batch; confirmations are emitted only after each action returns."""
    if not 1 <= len(order) <= 3 or len(roughing_slots) != len(order) or len(staging_slots) != len(order):
        raise ValueError("inconsistent batch lengths")
    for values, maximum in ((order, 6), (roughing_slots, 3), (staging_slots, 3)):
        if len(set(values)) != len(values) or any(type(v) is not int or not 1 <= v <= maximum for v in values):
            raise ValueError("invalid batch colours or ring numbers")

    def emit(row):
        if event_sink is not None:
            event_sink(row)

    robot.go_to_raw()
    for tray, colour in enumerate(order):
        robot.load_raw(tray, colour)
    robot.batch_confirm("batch_loaded", order)
    emit({"state": "batch_loaded", "batch": batch_index + 1,
          "codes": list(order)})

    robot.go_to_roughing()
    for tray, colour in enumerate(order):
        robot.place_roughing(tray, colour, roughing_slots[tray])
        emit({"state": "roughing_confirmed", "batch": batch_index + 1,
              "code": colour, "ring": roughing_slots[tray]})
    robot.event("roughing_batch_placed", codes=list(order))
    for tray, colour in enumerate(order):
        robot.recover_roughing(tray, colour, roughing_slots[tray])
    robot.batch_confirm("batch_recovered", order)
    emit({"state": "batch_recovered", "batch": batch_index + 1,
          "codes": list(order)})

    robot.go_to_staging()
    for tray, colour in enumerate(order):
        robot.place_staging(tray, colour, staging_slots[tray])
        emit({"state": "staging_confirmed", "batch": batch_index + 1,
              "code": colour, "ring": staging_slots[tray]})


def perform_task(robot, task, *, prepare_next_batch=None, on_batch_start=None,
                 batch_count=2, item_limit=None, event_sink=None):
    """Run the requested official batches from one validated task."""
    if isinstance(task, str):
        task = competition_task(task)
    if not isinstance(task, dict):
        raise ValueError("task must be a competition task code or mapping")
    try:
        batches = task["batches"]
        roughing_slots = task["roughing_slots"]
        staging_slots = task["staging_slots"]
    except KeyError as exc:
        raise ValueError(f"missing task field: {exc.args[0]}") from exc
    if not (len(batches) == len(roughing_slots) == len(staging_slots) == 2):
        raise ValueError("official task requires two batches")
    if type(batch_count) is not int or batch_count not in (1, 2):
        raise ValueError("batch_count must be 1 or 2")
    if item_limit is None:
        item_limit = 3
    if type(item_limit) is not int or not 1 <= item_limit <= 3:
        raise ValueError("item_limit must be 1..3")

    for batch_index in range(batch_count):
        order = list(batches[batch_index][:item_limit])
        roughing = list(roughing_slots[batch_index][:item_limit])
        staging = list(staging_slots[batch_index][:item_limit])
        if batch_index == 1 and prepare_next_batch is not None:
            prepare_next_batch(task, batch_index)
        if on_batch_start is not None:
            on_batch_start(task, batch_index, order, roughing, staging)
        perform_batch(robot, order, roughing, staging, event_sink=event_sink,
                      batch_index=batch_index)
    return task


def perform_task_with_ledger(robot, task, **kwargs):
    """Execute a task and return the confirmed rows and replay result."""
    external_sink = kwargs.pop("event_sink", None)
    rows = []

    def sink(row):
        rows.append(row)
        if external_sink is not None:
            external_sink(row)

    parsed = perform_task(robot, task, event_sink=sink, **kwargs)
    events = handling_events_to_ledger(parsed, rows)
    ledger = replay_ledger(parsed, events)
    return {"task": parsed, "rows": rows, "events": events, "ledger": ledger}
