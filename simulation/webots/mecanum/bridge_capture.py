"""Convert a timestamped raw UART capture into ``bridge_replay`` JSONL.

The Pi/F405 bridge codec has no newline delimiter: each frame ends in
``|`` followed by an eight digit CRC32 and the next frame starts with ``{``.
This adapter reconstructs those boundaries from raw bytes while retaining the
capture timestamp at which each frame ended.  It is intentionally transport
agnostic and does not send anything to hardware.

Supported input is the read-only CSV emitted by ``tools/serial-log.ps1``:
``timestamp,hex``.  The same conversion can later be used with a UART bridge
or a CAN-to-UART recorder after the physical framing is agreed.
"""
from __future__ import annotations

import argparse
import csv
import datetime as dt
import json
from pathlib import Path

from .bridge import decode
from .bridge_replay import write_log

_HEX = frozenset(b"0123456789abcdefABCDEF")


def _timestamp(value: str) -> float:
    """Parse an ISO-8601 capture timestamp into Unix seconds."""
    text = value.strip()
    if text.endswith("Z"):
        text = text[:-1] + "+00:00"
    parsed = dt.datetime.fromisoformat(text)
    if parsed.tzinfo is None:
        parsed = parsed.replace(tzinfo=dt.timezone.utc)
    return parsed.timestamp()


def read_csv_capture(path: str | Path) -> list[dict]:
    """Read serial-log CSV and reconstruct complete bridge frames."""
    chunks: list[tuple[bytes, float]] = []
    with Path(path).open("r", encoding="utf-8-sig", newline="") as stream:
        for line, row in enumerate(csv.DictReader(stream), start=2):
            if not row.get("timestamp") or row.get("hex") is None:
                raise ValueError(f"line {line}: expected timestamp,hex columns")
            try:
                data = bytes.fromhex(row["hex"])
            except ValueError as exc:
                raise ValueError(f"line {line}: invalid hex payload") from exc
            if data:
                chunks.append((data, _timestamp(row["timestamp"])))
    stream_data = b"".join(data for data, _ in chunks)
    if not stream_data:
        return []

    # Map each byte offset to the source chunk timestamp.  Captures are small
    # compared with a full replay log and this preserves nondecreasing times.
    ends: list[tuple[int, float]] = []
    offset = 0
    for data, timestamp in chunks:
        ends.append((offset + len(data), timestamp))
        offset += len(data)

    def timestamp_for(index: int) -> float:
        for end, timestamp in ends:
            if index < end:
                return timestamp
        return ends[-1][1]

    records: list[dict] = []
    start = 0
    while True:
        accepted = None
        frame_start = stream_data.find(b"{", start)
        while frame_start >= 0 and accepted is None:
            # A bridge JSON object may itself contain pipes and eight hex
            # digits. Treat each pipe as a delimiter candidate, accepting it
            # only when the bytes before it are a complete JSON object and the
            # following bytes contain the eight-character checksum. This also
            # permits arbitrary serial noise between complete frames, even if
            # that noise contains a brace.
            delimiter = stream_data.find(b"|", frame_start)
            while delimiter >= 0:
                raw_header = stream_data[frame_start:delimiter]
                checksum = stream_data[delimiter + 1:delimiter + 9]
                if len(checksum) == 8 and all(byte in _HEX for byte in checksum):
                    try:
                        body = json.loads(raw_header)
                        seq = body.get("seq")
                        kind = body.get("kind", "unknown")
                        if not isinstance(seq, int) or seq < 0 or not isinstance(kind, str):
                            raise ValueError
                        accepted = (delimiter + 9, seq, kind)
                        break
                    except Exception:
                        pass
                delimiter = stream_data.find(b"|", delimiter + 1)
            if accepted is None:
                frame_start = stream_data.find(b"{", frame_start + 1)

        if accepted is None:
            # There is a frame start but no complete terminator.  Preserve the
            # prior fail-closed behavior instead of silently dropping capture
            # bytes that may contain a partial frame.
            break

        finish, seq, kind = accepted
        frame = stream_data[frame_start:finish]
        records.append({
            "tx_time_s": timestamp_for(finish - 1),
            "rx_time_s": timestamp_for(finish - 1),
            "delivered": True,
            "seq": seq,
            "kind": kind,
            "frame": frame,
        })
        start = finish
    trailing = stream_data[start:]
    if trailing.strip():
        raise ValueError(f"incomplete trailing bridge bytes ({len(trailing)} bytes)")
    # ``write_log`` enforces frame decoding, timestamps and metadata.
    return records


def convert_csv(source: str | Path, destination: str | Path) -> int:
    records = read_csv_capture(source)
    if records:
        # Serial logs use wall-clock ISO timestamps while the bridge contract
        # uses the Pi's monotonic ``time_s``.  For valid frames, preserve the
        # contract clock exactly; this also handles several frames arriving in
        # one OS read.  Malformed frames fall back to relative capture time so
        # the endpoint can still count their CRC/schema failure.
        first_capture = records[0]["rx_time_s"]
        first_bridge = 0.0
        for index, record in enumerate(records):
            try:
                bridge_time = float(decode(record["frame"])["time_s"])
                if index == 0:
                    first_bridge = bridge_time
                record["tx_time_s"] = bridge_time
                record["rx_time_s"] = bridge_time
            except Exception:
                elapsed = record["rx_time_s"] - first_capture
                record["tx_time_s"] = first_bridge + elapsed
                record["rx_time_s"] = first_bridge + elapsed
    write_log(destination, records)
    return len(records)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path, help="serial-log CSV capture")
    parser.add_argument("destination", type=Path, help="bridge_replay JSONL output")
    args = parser.parse_args(argv)
    count = convert_csv(args.source, args.destination)
    print(f"converted {count} bridge frames: {args.destination}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
