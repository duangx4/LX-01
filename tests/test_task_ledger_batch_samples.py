import unittest

from raspberry_pi.task_ledger_batch import audit_payload
from raspberry_pi.task_plan import competition_task


class TaskLedgerBatchSampleTests(unittest.TestCase):
    """Regression samples using the high-level confirmation row shape."""

    code = "213+312+312+231"

    def _first_batch_confirmed(self):
        return [
            {"state": "batch_loaded", "batch": 1, "codes": [2, 1, 3]},
            {"state": "roughing_confirmed", "batch": 1, "code": 2, "ring": 3},
            {"state": "roughing_confirmed", "batch": 1, "code": 1, "ring": 1},
            {"state": "roughing_confirmed", "batch": 1, "code": 3, "ring": 2},
            {"state": "batch_recovered", "batch": 1, "codes": [2, 1, 3]},
            {"state": "staging_confirmed", "batch": 1, "code": 2, "ring": 3},
            {"state": "staging_confirmed", "batch": 1, "code": 1, "ring": 1},
            {"state": "staging_confirmed", "batch": 1, "code": 3, "ring": 2},
        ]

    def test_second_batch_first_piece_keeps_batch_and_colour(self):
        rows = self._first_batch_confirmed() + [
            {"state": "batch_loaded", "batch": 2, "codes": [3, 1, 2]},
            {"state": "roughing_confirmed", "batch": 2, "code": 3, "ring": 2},
        ]

        result = audit_payload({"task_code": self.code, "events": rows})

        self.assertEqual(result["status"], "incomplete")
        self.assertEqual(result["confirmation_events"], 16)
        task = competition_task(self.code)
        self.assertEqual(task["batches"][1][0], 3)
        self.assertEqual(task["roughing_slots"][1][0], 2)

    def test_roughing_ring_three_is_preserved_for_second_batch_item(self):
        rows = self._first_batch_confirmed() + [
            {"state": "batch_loaded", "batch": 2, "codes": [3, 1, 2]},
            {"state": "roughing_confirmed", "batch": 2, "code": 3, "ring": 2},
            {"state": "roughing_confirmed", "batch": 2, "code": 1, "ring": 3},
        ]

        result = audit_payload({"task_code": self.code, "events": rows})

        self.assertEqual(result["status"], "incomplete")
        self.assertEqual(result["confirmation_events"], 17)

    def test_summary_fields_do_not_count_as_inventory_confirmation(self):
        result = audit_payload({
            "task_code": self.code,
            "status": "passed",
            "staged": 6,
            "task_checks": {"second_batch_first": True, "roughing_ring_3": True},
        })

        self.assertEqual(result["status"], "invalid")
        self.assertEqual(result["reason"], "missing_events")
        self.assertEqual(result["confirmation_events"], 0)


if __name__ == "__main__":
    unittest.main()
