import copy
import unittest

from raspberry_pi.task_ledger import (LedgerReplayError, handling_events_to_ledger,
                                       ledger_event_timeline, replay_ledger)
from raspberry_pi.task_plan import competition_task


class TaskLedgerTimelineTests(unittest.TestCase):
    task = competition_task("213+312+312+231")

    def test_timeline_contains_two_batches_and_all_four_events_per_item(self):
        events = ledger_event_timeline(self.task)
        self.assertEqual(len(events), 24)
        self.assertEqual([event["sequence"] for event in events], list(range(1, 25)))
        self.assertEqual([event["type"] for event in events[:4]],
                         ["pick_confirmed"] * 3 + ["roughing_placed"])
        self.assertEqual(events[12]["batch"], 1)

    def test_second_staging_slot_follows_colour_mapping(self):
        events = ledger_event_timeline(self.task)
        staged = [event for event in events if event["type"] == "staged"]
        self.assertEqual([event["slot"] for event in staged[:3]], [3, 1, 2])
        self.assertEqual([event["slot"] for event in staged[3:]], [2, 1, 3])

    def test_complete_replay_is_accepted(self):
        events = ledger_event_timeline(self.task)
        self.assertEqual(replay_ledger(self.task, events), {"status": "complete", "confirmed": 24})

    def test_partial_replay_is_not_completion(self):
        events = ledger_event_timeline(self.task)
        self.assertEqual(replay_ledger(self.task, events[:11]),
                         {"status": "incomplete", "confirmed": 11, "expected": 24})

    def test_duplicate_and_out_of_order_events_are_rejected(self):
        events = ledger_event_timeline(self.task)
        duplicate = events[:4] + [copy.deepcopy(events[3])]
        with self.assertRaisesRegex(LedgerReplayError, "duplicate_or_old_sequence"):
            replay_ledger(self.task, duplicate)
        swapped = events[:]
        swapped[4], swapped[5] = swapped[5], swapped[4]
        with self.assertRaisesRegex(LedgerReplayError, "unexpected_event"):
            replay_ledger(self.task, swapped)

    def test_boolean_sequence_is_not_an_integer_sequence(self):
        events = ledger_event_timeline(self.task)
        events[0]["sequence"] = True
        with self.assertRaisesRegex(LedgerReplayError, "duplicate_or_old_sequence"):
            replay_ledger(self.task, events)

    def test_boolean_numeric_event_field_cannot_complete(self):
        events = ledger_event_timeline(self.task)
        events[0]["color"] = True
        with self.assertRaisesRegex(LedgerReplayError, "unexpected_event"):
            replay_ledger(self.task, events)

    def test_unknown_event_stops_without_claiming_success(self):
        events = ledger_event_timeline(self.task)
        unknown = copy.deepcopy(events[:8])
        unknown.append({"sequence": 9, "batch": 0, "item": 2,
                        "color": 3, "slot": 0, "type": "unknown"})
        self.assertEqual(replay_ledger(self.task, unknown),
                         {"status": "unknown", "failed_index": 8, "sequence": 9})

    def test_wrong_task_event_is_rejected(self):
        events = ledger_event_timeline(self.task)
        events[0]["color"] = 6
        with self.assertRaisesRegex(LedgerReplayError, "unexpected_event"):
            replay_ledger(self.task, events)

    def test_malformed_task_schema_is_a_ledger_error(self):
        with self.assertRaisesRegex(LedgerReplayError, "invalid task roughing_slots"):
            ledger_event_timeline({"batches": self.task["batches"]})

    def test_semantically_invalid_task_is_rejected(self):
        malformed = {
            "batches": [[1, 1, 2], [1, 2, 3]],
            "roughing_slots": [[1, 2, 3], [1, 2, 3]],
            "staging_slots": [[1, 2, 3], [1, 2, 3]],
        }
        with self.assertRaisesRegex(LedgerReplayError, "invalid task colors"):
            ledger_event_timeline(malformed)

    def test_repeated_handling_confirmation_cannot_advance_next_stage(self):
        rows = [
            {"state": "batch_loaded", "batch": 1, "codes": [2, 1, 3]},
            {"state": "roughing_confirmed", "batch": 1, "code": 2, "ring": 3},
            {"state": "roughing_confirmed", "batch": 1, "code": 2, "ring": 3},
        ]
        with self.assertRaisesRegex(LedgerReplayError, "unexpected_event"):
            handling_events_to_ledger(self.task, rows)

    def test_non_sequence_events_are_rejected_stably(self):
        with self.assertRaisesRegex(LedgerReplayError, "events_not_sequence"):
            replay_ledger(self.task, None)

    def test_premature_handling_confirmation_cannot_advance_ledger(self):
        rows = [{"state": "roughing_confirmed", "batch": 1,
                 "code": 2, "ring": 3}]
        with self.assertRaisesRegex(LedgerReplayError, "unexpected_event"):
            handling_events_to_ledger(self.task, rows)

    def test_non_sequence_handling_rows_are_rejected_stably(self):
        with self.assertRaisesRegex(LedgerReplayError, "rows_not_sequence"):
            handling_events_to_ledger(self.task, None)

    def test_non_mapping_handling_row_is_rejected_stably(self):
        with self.assertRaisesRegex(LedgerReplayError, "row_not_mapping"):
            handling_events_to_ledger(self.task, [None])

    def test_handling_confirmations_expand_to_the_same_timeline(self):
        rows = [
            {"state": "raw_route", "batch": 1},
            {"state": "batch_loaded", "batch": 1, "codes": [2, 1, 3]},
            {"state": "roughing_confirmed", "batch": 1, "code": 2, "ring": 3},
            {"state": "roughing_confirmed", "batch": 1, "code": 1, "ring": 1},
            {"state": "roughing_confirmed", "batch": 1, "code": 3, "ring": 2},
            {"state": "batch_recovered", "batch": 1, "codes": [2, 1, 3]},
            {"state": "staging_confirmed", "batch": 1, "code": 2, "ring": 3},
            {"state": "staging_confirmed", "batch": 1, "code": 1, "ring": 1},
            {"state": "staging_confirmed", "batch": 1, "code": 3, "ring": 2},
            {"state": "batch_loaded", "batch": 2, "codes": [3, 1, 2]},
            {"state": "roughing_confirmed", "batch": 2, "code": 3, "ring": 2},
            {"state": "roughing_confirmed", "batch": 2, "code": 1, "ring": 3},
            {"state": "roughing_confirmed", "batch": 2, "code": 2, "ring": 1},
            {"state": "batch_recovered", "batch": 2, "codes": [3, 1, 2]},
            {"state": "staging_confirmed", "batch": 2, "code": 3, "ring": 2},
            {"state": "staging_confirmed", "batch": 2, "code": 1, "ring": 1},
            {"state": "staging_confirmed", "batch": 2, "code": 2, "ring": 3},
        ]
        self.assertEqual(handling_events_to_ledger(self.task, rows), ledger_event_timeline(self.task))

    def test_handling_failure_becomes_unknown_not_complete(self):
        rows = [{"state": "batch_loaded", "batch": 1, "codes": [2, 1, 3]},
                {"state": "failure", "failure": "grasp_lost", "batch": 1}]
        events = handling_events_to_ledger(self.task, rows)
        self.assertEqual(replay_ledger(self.task, events)["status"], "unknown")

    def test_wrong_batch_confirmation_is_ignored_until_incomplete(self):
        rows = [{"state": "batch_loaded", "batch": 2, "codes": [3, 1, 2]}]
        events = handling_events_to_ledger(self.task, rows)
        self.assertEqual(replay_ledger(self.task, events)["status"], "incomplete")

    def test_boolean_batch_confirmation_does_not_advance_ledger(self):
        rows = [{"state": "batch_loaded", "batch": True, "codes": [2, 1, 3]}]
        events = handling_events_to_ledger(self.task, rows)
        self.assertEqual(events, [])
        self.assertEqual(replay_ledger(self.task, events)["status"], "incomplete")

    def test_boolean_code_and_ring_do_not_advance_handling_ledger(self):
        rows = [{"state": "batch_loaded", "batch": 1, "codes": [2, 1, 3]},
                {"state": "roughing_confirmed", "batch": 1,
                 "code": True, "ring": 3}]
        events = handling_events_to_ledger(self.task, rows)
        self.assertEqual(len(events), 3)
        rows[1]["code"] = 2
        rows[1]["ring"] = True
        events = handling_events_to_ledger(self.task, rows)
        self.assertEqual(len(events), 3)


if __name__ == "__main__":
    unittest.main()
