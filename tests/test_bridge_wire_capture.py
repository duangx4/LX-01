import csv
import json
import tempfile
import unittest
from pathlib import Path

from simulation.webots.mecanum.bridge_wire import encode
from simulation.webots.mecanum.bridge_wire_capture import convert_csv


class BridgeWireCaptureTests(unittest.TestCase):
    def test_chunked_csv_capture_reconstructs_frames_and_counts_damage(self):
        first = encode(1, 4, 100, b"abc")
        second = encode(2, 5, 200)
        damaged = bytearray(encode(3, 6, 300, b"bad"))
        damaged[-1] ^= 1
        chunks = [
            ("2026-11-09T12:00:00+00:00", (b"noise" + first[:7]).hex(" ")),
            ("2026-11-09T12:00:01+00:00", (first[7:] + bytes(damaged)[:5]).hex(" ")),
            ("2026-11-09T12:00:02+00:00", (bytes(damaged)[5:] + second + b"\xA5").hex(" ")),
        ]
        with tempfile.TemporaryDirectory() as directory:
            source = Path(directory) / "capture.csv"
            destination = Path(directory) / "replay.jsonl"
            with source.open("w", newline="", encoding="utf-8") as stream:
                writer = csv.writer(stream)
                writer.writerow(("timestamp", "hex"))
                writer.writerows(chunks)
            summary = convert_csv(source, destination)
            self.assertEqual(summary, {"frames": 2, "rejected_frames": 1, "trailing_bytes": 1})
            rows = [json.loads(line) for line in destination.read_text().splitlines()]
            self.assertEqual([row["seq"] for row in rows], [4, 5])
            self.assertEqual(rows[0]["time_ms"], 100)
            self.assertEqual(rows[1]["type"], 2)


if __name__ == "__main__":
    unittest.main()
