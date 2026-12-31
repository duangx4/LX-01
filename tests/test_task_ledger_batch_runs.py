import json
import tempfile
import unittest
from pathlib import Path

from raspberry_pi.task_ledger import ledger_event_timeline
from raspberry_pi.task_ledger_batch import audit_paths, audit_runs_file
from raspberry_pi.task_plan import competition_task


class TaskLedgerRunsJsonTests(unittest.TestCase):
    code = "213+312+312+231"

    def _write(self, payload):
        tmp = tempfile.TemporaryDirectory()
        path = Path(tmp.name) / "runs.json"
        path.write_text(json.dumps(payload), encoding="utf-8")
        self.addCleanup(tmp.cleanup)
        return path

    def test_top_level_array_is_summary_only_and_keeps_review_fields(self):
        path = self._write([{
            "job": "job-1", "task_read": self.code, "staged": 6,
            "reported_staged": 6, "state": "passed",
        }])
        result = audit_runs_file(path)
        self.assertEqual(len(result), 1)
        self.assertEqual(result[0]["status"], "invalid")
        self.assertEqual(result[0]["reason"], "summary_only_no_inventory_events")
        self.assertEqual(result[0]["task_code"], self.code)
        self.assertEqual(result[0]["job"], "job-1")
        self.assertEqual(result[0]["reported_staged"], 6)
        self.assertEqual(result[0]["index"], 0)
        self.assertEqual(Path(result[0]["source"]), path)

    def test_runs_object_and_explicit_failure_are_unknown(self):
        path = self._write({"runs": [
            {"job": "job-2", "task_code": self.code,
             "status": "aborted", "reason": "timeout"},
        ]})
        result = audit_runs_file(path)[0]
        self.assertEqual(result["status"], "unknown")
        self.assertEqual(result["reason"], "timeout")

    def test_missing_task_or_bad_structure_is_invalid(self):
        missing = audit_runs_file(self._write({"runs": [{"job": "x"}]}))[0]
        self.assertEqual(missing["reason"], "missing_task_code")
        bad = audit_runs_file(self._write({"summary": []}))[0]
        self.assertEqual(bad["reason"], "missing_runs_array")

    def test_task_code_readback_mismatch_is_invalid(self):
        result = audit_runs_file(self._write({"runs": [{
            "task_code": self.code, "task_read": "315+123+351+231"}] }))[0]
        self.assertEqual(result["status"], "invalid")
        self.assertEqual(result["reason"], "task_code_mismatch")

    def test_failed_state_without_status_is_unknown(self):
        result = audit_runs_file(self._write({"runs": [{
            "task_code": self.code, "state": "failed", "reason": "route_invalid_start"}] }))[0]
        self.assertEqual(result["status"], "unknown")
        self.assertEqual(result["reason"], "route_invalid_start")

    def test_task_failed_state_is_unknown_even_without_inventory_events(self):
        result = audit_runs_file(self._write({"runs": [{
            "task_code": self.code, "state": "task_failed", "staged": 0}] }))[0]
        self.assertEqual(result["status"], "unknown")
        self.assertEqual(result["reason"], "task_failed")

    def test_failed_state_overrides_complete_inventory_evidence(self):
        events = ledger_event_timeline(competition_task(self.code))
        result = audit_runs_file(self._write({"runs": [{
            "task_code": self.code, "state": "failed",
            "reason": "late_fault", "inventory_events": events}] }))[0]
        self.assertEqual(result["status"], "unknown")
        self.assertEqual(result["reason"], "late_fault")
        self.assertEqual(result["confirmation_events"], 24)

    def test_passed_summary_reason_is_not_failure(self):
        result = audit_runs_file(self._write({"runs": [{
            "task_code": self.code, "status": "passed", "reason": "three_agree"}] }))[0]
        self.assertEqual(result["status"], "invalid")
        self.assertEqual(result["reason"], "summary_only_no_inventory_events")

    def test_default_paths_unchanged_and_include_flag_discovers_runs(self):
        tmp = tempfile.TemporaryDirectory()
        root = Path(tmp.name)
        self.addCleanup(tmp.cleanup)
        (root / "result.json").write_text(
            json.dumps({"task_code": self.code, "events": []}), encoding="utf-8")
        (root / "runs.json").write_text(
            json.dumps({"runs": [{"task_code": self.code, "job": "j"}]}),
            encoding="utf-8")
        self.assertEqual(len(audit_paths([root])), 1)
        included = audit_paths([root], include_runs_json=True)
        self.assertEqual(len(included), 2)
        self.assertTrue(any(item.get("job") == "j" for item in included))


if __name__ == "__main__":
    unittest.main()
