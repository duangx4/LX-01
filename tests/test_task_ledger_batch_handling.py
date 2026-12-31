import json
import tempfile
import unittest
from pathlib import Path

from raspberry_pi.task_ledger_batch import audit_paths, audit_payload
from raspberry_pi.task_plan import competition_task


class TaskLedgerBatchHandlingResultTests(unittest.TestCase):
    code = "213+312+312+231"

    def _handling_events(self):
        task = competition_task(self.code)
        events = [{
            "state": "task_confirmed",
            "batch": 1,
            "observation": {"text": self.code},
        }]
        for batch in range(2):
            colours = task["batches"][batch]
            events.append({"state": "batch_loaded", "batch": batch + 1,
                           "codes": colours})
            for item, colour in enumerate(colours):
                events.append({
                    "state": "roughing_confirmed",
                    "batch": batch + 1,
                    "code": colour,
                    "ring": task["roughing_slots"][batch][item],
                })
            events.append({"state": "batch_recovered", "batch": batch + 1,
                           "codes": colours})
            for item, colour in enumerate(colours):
                events.append({
                    "state": "staging_confirmed",
                    "batch": batch + 1,
                    "code": colour,
                    "ring": task["staging_slots"][batch][item],
                })
        return events

    def test_task_code_is_read_from_task_confirmed_event(self):
        result = audit_payload({"events": self._handling_events()})
        self.assertEqual(result["task_code"], self.code)
        self.assertEqual(result["status"], "complete")
        self.assertEqual(result["confirmation_events"], 24)

    def test_handling_discovery_is_opt_in(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "handling_result.json"
            path.write_text(json.dumps({"events": self._handling_events()}),
                            encoding="utf-8")
            self.assertEqual(audit_paths([Path(tmp)]), [])
            results = audit_paths([Path(tmp)], include_handling_json=True)
        self.assertEqual(len(results), 1)
        self.assertEqual(results[0]["status"], "complete")

    def test_handling_only_avoids_default_result_and_jsonl_scan(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            handling = root / "handling_result.json"
            handling.write_text(json.dumps({"events": self._handling_events()}),
                                encoding="utf-8")
            (root / "result.json").write_text("{}", encoding="utf-8")
            (root / "mobile_trace.jsonl").write_text("{}\n", encoding="utf-8")
            results = audit_paths([root], include_handling_json=True,
                                  handling_only=True)
        self.assertEqual(len(results), 1)
        self.assertTrue(results[0]["source"].endswith("handling_result.json"))

    def test_summary_only_handling_result_is_not_complete(self):
        result = audit_payload({
            "task_code": self.code,
            "ok": True,
            "passed": True,
            "complete": True,
        })
        self.assertEqual(result["status"], "invalid")
        self.assertEqual(result["reason"], "missing_events")

    def test_failure_after_partial_confirmation_is_unknown(self):
        result = audit_payload({
            "events": self._handling_events()[:2],
            "failure": "grasp_presence_missing",
        })
        self.assertEqual(result["task_code"], self.code)
        self.assertEqual(result["status"], "unknown")
        self.assertEqual(result["reason"], "grasp_presence_missing")
        self.assertEqual(result["confirmation_events"], 3)

    def test_missing_task_confirmation_stays_invalid(self):
        result = audit_payload({"events": self._handling_events()[1:]})
        self.assertEqual(result["status"], "invalid")
        self.assertEqual(result["reason"], "missing_task_code")

    def test_wrong_ring_does_not_complete_handling_ledger(self):
        rows = self._handling_events()
        rows[2]["ring"] += 1
        result = audit_payload({"events": rows})
        self.assertEqual(result["status"], "invalid")

    def test_reordered_confirmation_is_rejected(self):
        rows = self._handling_events()
        rows[2], rows[3] = rows[3], rows[2]
        result = audit_payload({"events": rows})
        self.assertEqual(result["status"], "invalid")
        self.assertEqual(result["reason"], "unexpected_event")

    def test_duplicate_confirmation_is_rejected(self):
        rows = self._handling_events()
        rows.insert(3, rows[2].copy())
        result = audit_payload({"events": rows})
        self.assertEqual(result["status"], "invalid")
        self.assertEqual(result["reason"], "unexpected_event")

    def test_boolean_batch_is_not_an_integer_batch(self):
        rows = self._handling_events()
        rows[1]["batch"] = True
        result = audit_payload({"events": rows})
        self.assertEqual(result["status"], "invalid")
        self.assertEqual(result["reason"], "invalid_confirmation_batch")


if __name__ == "__main__":
    unittest.main()
