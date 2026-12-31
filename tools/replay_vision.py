"""Replay recorded images through the Pi algorithms without hardware or Webots."""
import json
import math
from pathlib import Path

import cv2
import numpy as np

from raspberry_pi.station_vision import WristMarks, WristPose
from raspberry_pi.vision import decode_task, detect_blocks

DATA = Path(__file__).resolve().parents[1] / "tests/fixtures/vision"


def index(folder):
    return json.loads((DATA / folder / "index.json").read_text(encoding="utf8"))


def frame(folder, name):
    # imdecode also handles non-ASCII Windows checkout paths.
    image = cv2.imdecode(np.frombuffer((DATA / folder / name).read_bytes(), np.uint8),
                         cv2.IMREAD_COLOR)
    if image is None:
        raise ValueError(f"Unreadable frame: {name}")
    return image


def wrist_pair(case, points):
    frames = case["frames"]
    station, ring = case["station"], case["ring"]
    current = frames[0]
    clock = current["stamp_ms"] - 1

    def select(i):
        nonlocal current
        current = frames[i]
        return True

    def capture():
        nonlocal clock
        stamp = current["stamp_ms"]
        clock = stamp + current["delay_ms"]
        return stamp, (pose(), frame("wrist", current["image"]))

    def pose():
        return WristPose(**current["optical"])

    # Recorded stopped visit; use optical poses and exposure time, not wall time.
    observer = WristMarks(
        station=station, points=points[station], parked=lambda: (station, 1),
        tracked_pose=lambda: tuple(current["tracker"]), heading=lambda: current["tracker"][2],
        select_view=select, wrist_pose=pose, capture=capture, now_ms=lambda: clock)
    observer.observe_mark(station, ring)
    return observer.take_site(ring), observer.reason


def replay():
    web = index("webots")
    for row in web["qr"]:
        result = decode_task(frame("webots", row["image"]), quarter_turn=True)
        text = result["text"] if result else None
        yield row["image"], text == row["text"], text

    for row in web["blocks"]:
        hits = detect_blocks(frame("webots", row["image"]), row["colour"],
                             expected_cap_radius_px=row["expected_cap_radius_px"])
        centres = [hit["center_px"] for hit in hits]
        ok = len(centres) == 1 and math.dist(centres[0], row["pixel"]) < 2
        yield row["image"], ok, f"colour={row['colour']} centre_px={np.round(centres, 2).tolist()}"

    wrist = index("wrist")
    for case in wrist["cases"]:
        site, reason = wrist_pair(case, wrist["points_m"])
        if case["expected_reason"] is not None:
            ok = site is None and reason == case["expected_reason"]
        else:
            ok = (reason is None and site is not None and site.cap is not None
                  and site.colour == case["expected_colour"])
        detail = (f"colour={site.colour} cap_mm={np.round(np.array(site.cap)*1000, 2).tolist()}"
                  if site and site.cap is not None else f"rejected: {reason}")
        yield f"{case['station']} ring={case['ring']} {case['name']}", ok, detail


if __name__ == "__main__":
    cv2.setNumThreads(1)
    results = list(replay())
    for label, ok, detail in results:
        print("PASS" if ok else "FAIL", label, detail)
    passed = sum(ok for _, ok, _ in results)
    print(f"{passed}/{len(results)}")
    raise SystemExit(0 if passed == len(results) == 12 else 1)
