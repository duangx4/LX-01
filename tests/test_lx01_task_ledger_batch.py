import json
import tempfile
import unittest
from pathlib import Path

from raspberry_pi.task_ledger import ledger_event_timeline
from raspberry_pi.task_ledger_batch import audit_file, audit_payload, audit_paths
from raspberry_pi.task_plan import competition_task


class TaskLedgerBatchAuditTests(unittest.TestCase):
    code = "213+312+312+231"
    task = competition_task(code)

    def _rows(self):
        return [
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

    def test_complete_high_level_payload(self):
        result = audit_payload({"task_code": self.code, "events": self._rows()})
        self.assertEqual(result["status"], "complete")
        self.assertEqual(result["confirmation_events"], 24)

    def test_first_batch_only_is_incomplete(self):
        result = audit_payload({"task_code": self.code, "events": self._rows()[:8]})
        self.assertEqual(result["status"], "incomplete")
        self.assertEqual(result["confirmation_events"], 12)

    def test_failure_is_unknown(self):
        result = audit_payload({"task_code": self.code, "status": "failed",
                                "reason": "grasp_lost", "events": self._rows()[:8]})
        self.assertEqual(result["status"], "unknown")
        self.assertIn("grasp_lost", result["reason"])

    def test_missing_task_and_missing_fields_are_invalid(self):
        self.assertEqual(audit_payload({"events": self._rows()})["reason"], "missing_task_code")
        self.assertEqual(audit_payload({"task_code": self.code})["reason"], "missing_events")
        missing_codes = audit_payload({"task_code": self.code,
                                       "events": [{"state": "batch_loaded", "batch": 1}]})
        self.assertEqual(missing_codes["status"], "invalid")
        self.assertEqual(missing_codes["reason"], "missing_confirmation_field:codes")
        missing_ring = audit_payload({"task_code": self.code,
                                      "events": [{"state": "roughing_confirmed", "batch": 1,
                                                   "code": 2}]})
        self.assertEqual(missing_ring["status"], "invalid")
        self.assertEqual(missing_ring["reason"], "missing_confirmation_field:code_or_ring")

    def test_out_of_order_confirmation_is_invalid(self):
        rows = self._rows()
        rows[1], rows[2] = rows[2], rows[1]
        result = audit_payload({"task_code": self.code, "events": rows})
        self.assertEqual(result["status"], "invalid")
        self.assertEqual(result["reason"], "unexpected_event")

    def test_duplicate_confirmation_is_invalid(self):
        rows = self._rows()
        rows.insert(2, rows[1].copy())
        result = audit_payload({"task_code": self.code, "events": rows})
        self.assertEqual(result["status"], "invalid")

    def test_legacy_display_frames_are_audited_without_using_status(self):
        frames = []
        for event in ledger_event_timeline(self.task):
            kind = {"pick_confirmed": "raw_pick", "roughing_placed": "rough_place",
                    "roughing_recovered": "rough_pick", "staged": "staging_place"}[event["type"]]
            piece = event["color"] if event["batch"] == 0 else event["color"] + 6
            frames.append({"event": kind, "piece": piece})
        result = audit_payload({"observed_task": {"text": self.code},
                                "status": "failed", "display_frames": frames})
        self.assertEqual(result["status"], "unknown")
        self.assertEqual(result["confirmation_events"], 24)

    def test_batch_scan_reports_each_source(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            (root / "result.json").write_text(
                json.dumps({"task_code": self.code, "events": self._rows()}), encoding="utf8")
            (root / "broken.jsonl").write_text('{"task_code":"' + self.code + '"}\n{bad}\n', encoding="utf8")
            results = audit_paths([root])
            self.assertEqual(len(results), 2)
            self.assertEqual({item["status"] for item in results}, {"complete", "invalid"})
            self.assertTrue(all(Path(item["source"]).exists() for item in results))


if __name__ == "__main__":
    unittest.main()
