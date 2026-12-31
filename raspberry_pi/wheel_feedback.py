"""Wheel positions actually reported by the four Emm drives, in FL/FR/RL/RR order."""
from dataclasses import dataclass
import math
import struct
import time

from .bridge_wire import decode_stream, WHEEL_REPORT
from .kinematics import forward

NODES = (1, 3, 2, 4)
REPORT_PAYLOAD_BYTES = 2 + 5 * len(NODES)
MAX_AGE_MS = 100
FORWARD_SIGNS = (1, -1, 1, -1)
GEOMETRY = {"wheel_radius_m": .038, "wheelbase_m": .203, "track_m": .221}


@dataclass(frozen=True)
class WheelReport:
    sequence: int
    time_ms: int
    counts: tuple
    ages_ms: tuple
    received_ms: int

    def fresh_counts(self, now_ms, max_age_ms=MAX_AGE_MS):
        elapsed = max(0, now_ms - self.received_ms)
        return tuple(c if age is not None and age + elapsed <= max_age_ms else None
                     for c, age in zip(self.counts, self.ages_ms))


def decode_report(message, received_ms):
    payload = message["payload"]
    if message["type"] != WHEEL_REPORT or len(payload) != REPORT_PAYLOAD_BYTES:
        raise ValueError("wheel feedback frame type or length")
    valid, negative = payload[:2]
    if valid & ~15 or negative & ~valid:
        raise ValueError("invalid wheel mask")
    counts, ages = [], []
    for i in range(4):
        age, magnitude = struct.unpack_from("<BI", payload, 2 + i*5)
        present = bool(valid & (1 << i))
        if present == (age == 255) or (not present and magnitude):
            raise ValueError("inconsistent wheel status")
        signed = -magnitude if negative & (1 << i) else magnitude
        counts.append(signed if present else None)
        ages.append(age if present else None)
    return WheelReport(message["seq"], message["time_ms"], tuple(counts), tuple(ages), received_ms)


def body_increment(previous, current, now_ms):
    """Return (forward m, left m, yaw rad) for two complete adjacent snapshots."""
    # Fixed 20 RPM deployment ceiling plus measurement jitter.
    return _bounded_increment(previous, current, now_ms, 30)


def _bounded_increment(previous, current, now_ms, rpm_bound):
    if previous is None or (current.sequence - previous.sequence) % 2**32 != 1:
        return None
    if None in current.fresh_counts(now_ms) or None in previous.fresh_counts(previous.received_ms):
        return None
    dt = (current.time_ms - previous.time_ms) % 2**32
    if not 0 < dt <= MAX_AGE_MS:
        return None
    deltas = []
    for i, sign in enumerate(FORWARD_SIGNS):
        dt_ms = dt + previous.ages_ms[i] - current.ages_ms[i]
        counts = current.counts[i] - previous.counts[i]
        if dt_ms <= 0 or abs(counts) > 65536 * (rpm_bound / 60) * dt_ms / 1000 + 2:
            return None
        deltas.append(sign * counts * math.tau / 65536)
    return forward(deltas, GEOMETRY)


def read_reports(stream, *, live=False, duration_s=1.0):
    """Yield decoded snapshots. A live serial stream must have a bounded read timeout."""
    deadline = time.monotonic() + duration_s
    pending = b""
    while not live or time.monotonic() < deadline:
        if live:
            data = stream.read(min(1024, max(1, stream.in_waiting)))
        else:
            data = stream.read(4096)
        if not data:
            if live:
                continue
            return
        received = int(time.monotonic()*1000)
        frames, pending, _ = decode_stream(pending + data)
        # decode_stream preserves trailing bytes without a magic for capture
        # callers. A receiver only needs a candidate header and its suffix.
        if not pending.startswith(b"\xa5"):
            pending = b""
        for frame in frames:
            if frame["type"] == WHEEL_REPORT:
                try:
                    yield decode_report(frame, received)
                except ValueError:
                    continue
