"""Regression checks for the private handoff dataset. No arena PDF required."""
from collections import defaultdict
import json
from statistics import mean
import unittest

from raspberry_pi.task_ledger_batch import audit_file
from simulation.webots.mecanum.lx01_timed_replay import pi_ledger_window
from tools.replay_vision import DATA, index, replay


class HandoffTests(unittest.TestCase):
    def test_images_and_rejections(self):
        results = list(replay())
        self.assertEqual(len(results), 12)
        for label, ok, detail in results:
            with self.subTest(sample=label):
                self.assertTrue(ok, detail)

    def test_timed_runs(self):
        groups = defaultdict(dict)
        for row in index("timing"):
            path = DATA / "timing" / row["ledger"]
            events = [json.loads(line) for line in path.read_text(encoding="utf8").splitlines()]
            with self.subTest(ledger=path.name):
                self.assertEqual(events[0]["observation"]["text"], row["task"])
                self.assertEqual(events[0]["time_s"], 0)
                self.assertEqual(round(events[-1]["time_s"] * 1000), row["elapsed_ms"])
                full, early = audit_file(path), pi_ledger_window(path)
                self.assertEqual((full["status"], full["confirmation_events"]), ("complete", 24))
                self.assertEqual(full["confirmation_events"], row["confirmed"])
                self.assertEqual(early["confirmation_events"], row["ledger_180s"])
                key = tuple(row[k] for k in ("task", "offset_s", "traction", "period_s",
                                              "direction", "route", "cruise_rpm"))
                cases = groups[row["policy"]]
                self.assertNotIn(key, cases)
                cases[key] = row
        self.assertEqual(set(groups), {"single", "paired"})
        self.assertEqual(groups["single"].keys(), groups["paired"].keys())
        for policy, ms in (("single", 275385), ("paired", 274200)):
            rows = groups[policy].values()
            self.assertEqual(len(rows), 18)
            self.assertEqual(round(mean(r["elapsed_ms"] for r in rows)), ms)
            self.assertEqual(sum(r["ledger_180s"] >= 15 for r in rows), 5)
            self.assertEqual(sum(r["ledger_180s"] == 24 for r in rows), 0)
