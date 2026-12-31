import copy
import json
import unittest
from pathlib import Path

from raspberry_pi.task_ledger_batch import audit_file, audit_payload


class TaskLedgerReplayGapFixtureTests(unittest.TestCase):
    fixture = (Path(__file__).parent / "fixtures" / "task_ledger_batch"
               / "replay_first_batch_prefix.json")

    def _payload(self):
        return json.loads(self.fixture.read_text(encoding="utf-8"))

    def test_truncated_replay_prefix_is_incomplete(self):
        result = audit_file(self.fixture)

        self.assertEqual(result["status"], "incomplete")
        self.assertEqual(result["confirmation_events"], 12)
        self.assertEqual(result["reason"], "confirmed_12_of_24")

    def test_missing_target_number_is_invalid_not_truncation(self):
        payload = self._payload()
        del payload["report"]["events"][1]["target_number"]

        result = audit_payload(payload, source="missing-target-number")

        self.assertEqual(result["status"], "invalid")
        self.assertEqual(result["confirmation_events"], 0)
        self.assertEqual(result["reason"], "missing_replay_target_slot")

    def test_truncation_has_no_missing_target_slot_reason(self):
        payload = self._payload()
        truncated = copy.deepcopy(payload)
        truncated["report"]["events"] = truncated["report"]["events"][:11]

        result = audit_payload(truncated, source="truncated-before-final-staging")

        self.assertEqual(result["status"], "incomplete")
        self.assertEqual(result["confirmation_events"], 11)
        self.assertEqual(result["reason"], "confirmed_11_of_24")


if __name__ == "__main__":
    unittest.main()
