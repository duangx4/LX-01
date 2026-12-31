import csv
import tempfile
import unittest
from pathlib import Path

from simulation.webots.mecanum.bridge import RaspberryPiEndpoint
from simulation.webots.mecanum.bridge_capture import convert_csv
from simulation.webots.mecanum.bridge_replay import replay_log


class BridgeCaptureTests(unittest.TestCase):
    def test_reconstructs_frames_across_arbitrary_noise_and_pipe_text(self):
        pi = RaspberryPiEndpoint()
        first = pi.observation("vision", 0.0, {"text": "pipe|deadbeef"})
        second = pi.stop(0.032)
        # The bytes between frames model console/UART noise.  They are not
        # valid bridge frames and must not be joined to the preceding frame.
        chunks = [
            ("2026-11-10T12:00:00+00:00", (first + b"\x00{console}\xffnoise" + second).hex(" ")),
        ]
        with tempfile.TemporaryDirectory() as directory:
            source = Path(directory) / "capture.csv"
            destination = Path(directory) / "replay.jsonl"
            with source.open("w", newline="", encoding="utf-8") as stream:
                writer = csv.writer(stream)
                writer.writerow(("timestamp", "hex"))
                writer.writerows(chunks)

            self.assertEqual(convert_csv(source, destination), 2)
            replay = replay_log(destination)
            self.assertEqual(replay["stats"]["accepted"], 2)
            self.assertEqual(replay["stats"]["crc_errors"], 0)
            self.assertEqual(replay["last_kind"], "stop:remote")


if __name__ == "__main__":
    unittest.main()
