"""Convert ``serial-log.ps1`` CSV captures for the candidate binary bridge.

The converter is read-only. It joins arbitrary serial read chunks, preserves
the capture timestamp at each frame boundary, writes valid frames as JSONL,
and reports rejected frames/trailing bytes separately instead of pretending
that a damaged capture was clean.
"""
from __future__ import annotations

import argparse
import base64
import csv
import datetime as dt
import json
from pathlib import Path

from .bridge_wire import HEADER, CRC, MAGIC, MAX_PAYLOAD, decode


def _timestamp(value: str) -> float:
    text = value.strip()
    if text.endswith("Z"):
        text = text[:-1] + "+00:00"
    parsed = dt.datetime.fromisoformat(text)
    if parsed.tzinfo is None:
        parsed = parsed.replace(tzinfo=dt.timezone.utc)
    return parsed.timestamp()


def _read_capture(path: str | Path) -> tuple[bytes, list[tuple[int, float]]]:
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
    ends: list[tuple[int, float]] = []
    offset = 0
    for data, timestamp in chunks:
        offset += len(data)
        ends.append((offset, timestamp))
    return b"".join(data for data, _ in chunks), ends


def _timestamp_for(offset: int, ends: list[tuple[int, float]]) -> float:
    for end, timestamp in ends:
        if offset < end:
            return timestamp
    return ends[-1][1]


def convert_csv(source: str | Path, destination: str | Path) -> dict:
    data, ends = _read_capture(source)
    destination = Path(destination)
    destination.parent.mkdir(parents=True, exist_ok=True)
    rows: list[dict] = []
    rejected = 0
    offset = 0
    while True:
        start = data.find(bytes((MAGIC,)), offset)
        if start < 0:
            trailing = data[offset:]
            break
        if len(data) - start < HEADER.size:
            trailing = data[start:]
            break
        length = data[start + 11]
        if length > MAX_PAYLOAD:
            rejected += 1
            offset = start + 1
            continue
        total = HEADER.size + length + CRC.size
        if len(data) - start < total:
            trailing = data[start:]
            break
        candidate = data[start:start + total]
        try:
            message = decode(candidate)
        except ValueError:
            rejected += 1
            offset = start + 1
            continue
        capture_time = _timestamp_for(start + total - 1, ends)
        rows.append({
            "index": len(rows),
            "capture_time_s": capture_time,
            "type": message["type"],
            "seq": message["seq"],
            "time_ms": message["time_ms"],
            "payload_hex": message["payload"].hex(" "),
            "frame_b64": base64.b64encode(candidate).decode("ascii"),
        })
        offset = start + total
    with destination.open("w", encoding="utf-8") as stream:
        for row in rows:
            stream.write(json.dumps(row, separators=(",", ":"), ensure_ascii=False) + "\n")
    return {"frames": len(rows), "rejected_frames": rejected, "trailing_bytes": len(trailing)}


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("destination", type=Path)
    args = parser.parse_args(argv)
    print(json.dumps(convert_csv(args.source, args.destination), ensure_ascii=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
