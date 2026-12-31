import unittest

from raspberry_pi.task_ledger_batch import main, summarize_results


class TaskLedgerBatchSummaryTests(unittest.TestCase):
    def test_summary_keeps_status_and_task_breakdowns(self):
        rows = [
            {"task_code": "213+312+312+231", "status": "complete"},
            {"task_code": "213+312+312+231", "status": "incomplete"},
            {"task_code": "615+231+156+213", "status": "invalid"},
            {"task_code": None, "status": "invalid"},
        ]

        summary = summarize_results(rows)

        self.assertEqual(summary["total"], 4)
        self.assertEqual(summary["by_status"],
                         {"complete": 1, "incomplete": 1, "invalid": 2})
        self.assertEqual(summary["by_reason"], {"unspecified": 4})
        self.assertEqual(summary["by_first_missing"], {})
        self.assertEqual(summary["confirmation_events"], 0)
        self.assertEqual(summary["expected_events"], 0)
        self.assertEqual(summary["unconfirmed_events"], 0)
        self.assertEqual(summary["by_task"]["213+312+312+231"], {
            "total": 2,
            "by_status": {"complete": 1, "incomplete": 1},
            "confirmation_events": 0,
            "expected_events": 0,
            "by_first_missing": {},
            "unconfirmed_events": 0,
        })
        self.assertEqual(summary["by_task"]["615+231+156+213"], {
            "total": 1,
            "by_status": {"invalid": 1},
            "confirmation_events": 0,
            "expected_events": 0,
            "by_first_missing": {},
            "unconfirmed_events": 0,
        })

    def test_summary_ignores_non_mapping_rows(self):
        summary = summarize_results([None, "bad", {"status": "unknown"}])
        self.assertEqual(summary["total"], 3)
        self.assertEqual(summary["by_status"], {"unknown": 1})
        self.assertEqual(summary["by_reason"], {"unspecified": 1})
        self.assertEqual(summary["by_task"], {})

    def test_summary_adds_confirmation_gaps(self):
        summary = summarize_results([
            {"task_code": "213+312+312+231", "status": "complete",
             "confirmation_events": 24, "expected_events": 24},
            {"task_code": "213+312+312+231", "status": "incomplete",
             "confirmation_events": 12, "expected_events": 24,
             "first_missing": {"batch": 2, "item": 0, "color": 3,
                               "slot": 0, "type": "pick_confirmed"}},
        ])
        self.assertEqual(summary["confirmation_events"], 36)
        self.assertEqual(summary["expected_events"], 48)
        self.assertEqual(summary["unconfirmed_events"], 12)
        self.assertEqual(summary["by_first_missing"], {
            "batch2/item0/color3/slot0/pick_confirmed": 1,
        })
        self.assertEqual(summary["by_task"]["213+312+312+231"]["confirmation_events"], 36)
        self.assertEqual(summary["by_task"]["213+312+312+231"]["expected_events"], 48)
        self.assertEqual(summary["by_task"]["213+312+312+231"]["by_first_missing"], {
            "batch2/item0/color3/slot0/pick_confirmed": 1,
        })
        self.assertEqual(summary["by_task"]["213+312+312+231"]["unconfirmed_events"], 12)

    def test_narrow_scan_flags_require_matching_include_flag(self):
        with self.assertRaises(SystemExit) as handling:
            main([".", "--handling-only"])
        self.assertEqual(handling.exception.code, 2)
        with self.assertRaises(SystemExit) as replay:
            main([".", "--replay-only"])
        self.assertEqual(replay.exception.code, 2)


if __name__ == "__main__":
    unittest.main()
