import json
import tempfile
import unittest
from pathlib import Path

from raspberry_pi.task_ledger_batch import audit_file, audit_payload, audit_paths
from raspberry_pi.task_ledger import ledger_event_timeline
from raspberry_pi.task_plan import competition_task


class TaskLedgerReplayReportTests(unittest.TestCase):
    code = "213+312+312+231"

    def _report_rows(self, missing_key=None):
        task = competition_task(self.code)
        by_type = {
            "pick_confirmed": ("raw_table", "tray"),
            "roughing_placed": ("tray", "rough"),
            "roughing_recovered": ("floor", "tray"),
            "staged": ("tray", "staging"),
        }
        rows = []
        # Replay reports are per-material, unlike the ledger's stage grouping.
        for batch in range(2):
            for item, colour in enumerate(task["batches"][batch]):
                for event in ledger_event_timeline(task):
                    if event["batch"] != batch or event["item"] != item:
                        continue
                    source, station = by_type[event["type"]]
                    row = {
                        "batch": batch + 1,
                        "material_id": colour + (6 if batch else 0),
                        "colour": colour,
                        "source": source,
                        "station": station,
                        "slot": item,
                        "missing": [],
                        "verified_s": float(len(rows) + 1),
                    }
                    if event["type"] == "roughing_placed":
                        row["target_number"] = task["roughing_slots"][batch][item]
                    elif event["type"] == "staged":
                        row["target_number"] = task["staging_slots"][batch][item]
                    if missing_key == (batch, item, event["type"]):
                        row["missing"] = ["supported_open_s"]
                    rows.append(row)
        return rows

    def test_verified_report_events_are_reordered_into_complete_ledger(self):
        result = audit_payload({
            "replay_status": "verified",
            "report": {"task": self.code, "events": self._report_rows()},
        })
        self.assertEqual(result["status"], "complete")
        self.assertEqual(result["confirmation_events"], 24)
        self.assertNotIn("first_missing", result)

    def test_missing_second_batch_first_piece_stops_at_confirmed_prefix(self):
        rows = self._report_rows((1, 0, "pick_confirmed"))
        result = audit_payload({
            "replay_status": "verified",
            "report": {"task": self.code, "events": rows},
        })
        self.assertEqual(result["status"], "incomplete")
        self.assertEqual(result["confirmation_events"], 12)
        self.assertEqual(result["first_missing"], {
            "sequence": 13,
            "batch": 2,
            "item": 0,
            "color": 3,
            "slot": 0,
            "type": "pick_confirmed",
        })

    def test_replay_failure_overrides_inventory_rows(self):
        result = audit_payload({
            "replay_status": "failed",
            "error": "mobile_trace_truncated",
            "report": {"task": self.code, "events": self._report_rows()[:4]},
        })
        self.assertEqual(result["status"], "unknown")
        self.assertEqual(result["reason"], "mobile_trace_truncated")

    def test_missing_target_slot_is_invalid(self):
        rows = self._report_rows()
        rows[3].pop("target_number")
        result = audit_payload({
            "replay_status": "verified",
            "report": {"task": self.code, "events": rows},
        })
        self.assertEqual(result["status"], "invalid")
        self.assertEqual(result["reason"], "missing_replay_target_slot")
        self.assertEqual(result["invalid_event"], {
            "row_index": 3,
            "batch": 1,
            "item": 0,
            "color": 2,
            "station": "staging",
            "expected_slot": 3,
        })

    def test_planar_ring_estimate_does_not_replace_target_slot(self):
        rows = self._report_rows()
        rows[3].pop("target_number")
        rows[3]["planar"] = {"ring": 1, "points": 15}
        result = audit_payload({
            "replay_status": "verified",
            "report": {"task": self.code, "events": rows},
        })
        self.assertEqual(result["status"], "invalid")
        self.assertEqual(result["reason"], "missing_replay_target_slot")

    def test_target_slot_mismatch_reports_the_offending_row(self):
        rows = self._report_rows()
        rows[1]["target_number"] = 99
        result = audit_payload({
            "replay_status": "verified",
            "report": {"task": self.code, "events": rows},
        })
        self.assertEqual(result["status"], "invalid")
        self.assertEqual(result["reason"], "replay_target_slot_mismatch")
        self.assertEqual(result["invalid_event"], {
            "row_index": 1,
            "batch": 1,
            "item": 0,
            "color": 2,
            "station": "rough",
            "expected_slot": 3,
        })

    def test_source_slot_mismatch_is_invalid_and_located(self):
        rows = self._report_rows()
        rows[1]["slot"] = 99
        result = audit_payload({
            "replay_status": "verified",
            "report": {"task": self.code, "events": rows},
        })
        self.assertEqual(result["status"], "invalid")
        self.assertEqual(result["reason"], "replay_source_slot_mismatch")
        self.assertEqual(result["invalid_event"], {
            "row_index": 1,
            "batch": 1,
            "item": 0,
            "color": 2,
            "station": "rough",
            "expected_source_slot": 0,
            "observed_source_slot": 99,
        })

    def test_material_id_mismatch_is_invalid_and_located(self):
        rows = self._report_rows()
        rows[0]["material_id"] = 999
        result = audit_payload({
            "replay_status": "verified",
            "report": {"task": self.code, "events": rows},
        })
        self.assertEqual(result["status"], "invalid")
        self.assertEqual(result["reason"], "replay_material_id_mismatch")
        self.assertEqual(result["invalid_event"], {
            "row_index": 0,
            "batch": 1,
            "item": 0,
            "color": 2,
            "station": "tray",
            "expected_material_id": 2,
            "observed_material_id": 999,
        })

    def test_missing_material_id_cannot_complete_replay(self):
        rows = self._report_rows()
        rows[-1].pop("material_id")
        result = audit_payload({
            "replay_status": "verified",
            "report": {"task": self.code, "events": rows},
        })
        self.assertEqual(result["status"], "invalid")
        self.assertEqual(result["reason"], "replay_material_id_mismatch")

    def test_invalid_verified_time_is_rejected_and_located(self):
        rows = self._report_rows()
        rows[0]["verified_s"] = "40.192"
        result = audit_payload({
            "replay_status": "verified",
            "report": {"task": self.code, "events": rows},
        })
        self.assertEqual(result["status"], "invalid")
        self.assertEqual(result["reason"], "invalid_replay_verified_time")
        self.assertEqual(result["invalid_event"], {
            "row_index": 0,
            "batch": 1,
            "item": 0,
            "color": 2,
            "station": "tray",
            "observed_verified_s": "40.192",
        })

    def test_nan_verified_time_is_rejected(self):
        rows = self._report_rows()
        rows[0]["verified_s"] = float("nan")
        result = audit_payload({
            "replay_status": "verified",
            "report": {"task": self.code, "events": rows},
        })
        self.assertEqual(result["status"], "invalid")
        self.assertEqual(result["reason"], "invalid_replay_verified_time")

    def test_boolean_batch_is_not_an_integer_batch(self):
        rows = self._report_rows()
        rows[0]["batch"] = True
        result = audit_payload({
            "replay_status": "verified",
            "report": {"task": self.code, "events": rows},
        })
        self.assertEqual(result["status"], "invalid")
        self.assertEqual(result["reason"], "invalid_replay_batch")

    def test_audit_file_reads_report_task(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "replay.json"
            path.write_text(json.dumps({
                "replay_status": "verified",
                "report": {"task": self.code, "events": self._report_rows()},
            }), encoding="utf-8")
            result = audit_file(path)
        self.assertEqual(result["task_code"], self.code)
        self.assertEqual(result["status"], "complete")

    def test_replay_discovery_is_opt_in(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            (root / "replay.json").write_text(json.dumps({
                "replay_status": "verified",
                "report": {"task": self.code, "events": self._report_rows()},
            }), encoding="utf-8")
            self.assertEqual(audit_paths([root]), [])
            results = audit_paths([root], include_replay_json=True)
        self.assertEqual(len(results), 1)
        self.assertEqual(results[0]["status"], "complete")

    def test_replay_only_avoids_default_result_and_jsonl_scan(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            (root / "replay.json").write_text(json.dumps({
                "replay_status": "verified",
                "report": {"task": self.code, "events": self._report_rows()},
            }), encoding="utf-8")
            (root / "result.json").write_text("{}", encoding="utf-8")
            (root / "mobile_trace.jsonl").write_text("{}\n", encoding="utf-8")
            results = audit_paths([root], include_replay_json=True,
                                  replay_only=True)
        self.assertEqual(len(results), 1)
        self.assertTrue(results[0]["source"].endswith("replay.json"))


if __name__ == "__main__":
    unittest.main()
