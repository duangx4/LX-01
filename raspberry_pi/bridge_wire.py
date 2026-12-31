"""Candidate v0 binary Pi↔F405 framing.

This is deliberately separate from the current JSON process-boundary bridge.
It provides a byte-stream codec for eventual UART transport; the interface is
not frozen until the Pi and electrical teams confirm payload units and wiring.
"""
from __future__ import annotations

import struct
import zlib

MAGIC = 0xA5
VERSION = 1
MAX_PAYLOAD = 32
HEADER = struct.Struct("<BBBII B")
CRC = struct.Struct("<I")
MOTION = struct.Struct("<hhh")
WHEEL_REPORT = 16


def encode(frame_type: int, sequence: int, time_ms: int, payload: bytes = b"") -> bytes:
    if frame_type not in (1, 2, 3, WHEEL_REPORT):
        raise ValueError("invalid bridge frame type")
    if not 0 <= sequence <= 0xFFFFFFFF or not 0 <= time_ms <= 0xFFFFFFFF:
        raise ValueError("sequence/time outside uint32")
    if not isinstance(payload, bytes) or len(payload) > MAX_PAYLOAD:
        raise ValueError("payload outside 0..32 bytes")
    body = HEADER.pack(MAGIC, VERSION, frame_type, sequence, time_ms, len(payload)) + payload
    return body + CRC.pack(zlib.crc32(body) & 0xFFFFFFFF)


def decode(frame: bytes) -> dict:
    if len(frame) < HEADER.size + CRC.size:
        raise ValueError("frame too short")
    magic, version, frame_type, sequence, time_ms, length = HEADER.unpack_from(frame)
    if magic != MAGIC or version != VERSION or frame_type not in (1, 2, 3, WHEEL_REPORT):
        raise ValueError("frame header")
    if length > MAX_PAYLOAD or len(frame) != HEADER.size + length + CRC.size:
        raise ValueError("frame length")
    expected = CRC.unpack_from(frame, HEADER.size + length)[0]
    if zlib.crc32(frame[: HEADER.size + length]) & 0xFFFFFFFF != expected:
        raise ValueError("frame crc")
    return {"type": frame_type, "seq": sequence, "time_ms": time_ms,
            "payload": frame[HEADER.size:HEADER.size + length]}


def encode_motion(sequence: int, time_ms: int, vx_mm_s: int, vy_mm_s: int,
                  wz_mrad_s: int) -> bytes:
    """Encode the candidate bounded motion payload in little-endian units."""
    values = (vx_mm_s, vy_mm_s, wz_mrad_s)
    if not all(isinstance(value, int) and -32768 <= value <= 32767 for value in values):
        raise ValueError("motion values outside int16")
    if abs(vx_mm_s) > 500 or abs(vy_mm_s) > 500 or abs(wz_mrad_s) > 3000:
        raise ValueError("motion values outside candidate safety bounds")
    return encode(1, sequence, time_ms, MOTION.pack(*values))


def decode_motion(message: dict) -> tuple[int, int, int]:
    if message.get("type") != 1 or len(message.get("payload", b"")) != MOTION.size:
        raise ValueError("motion payload")
    values = MOTION.unpack(message["payload"])
    if abs(values[0]) > 500 or abs(values[1]) > 500 or abs(values[2]) > 3000:
        raise ValueError("motion bounds")
    return values


def decode_stream(data: bytes) -> tuple[list[dict], bytes, int]:
    """Decode complete frames, returning (frames, trailing, rejected_count)."""
    frames: list[dict] = []
    rejected = 0
    offset = 0
    while True:
        start = data.find(bytes((MAGIC,)), offset)
        if start < 0:
            return frames, data[offset:], rejected
        if len(data) - start < HEADER.size:
            return frames, data[start:], rejected
        length = data[start + 11]
        if length > MAX_PAYLOAD:
            rejected += 1
            offset = start + 1
            continue
        total = HEADER.size + length + CRC.size
        if len(data) - start < total:
            return frames, data[start:], rejected
        candidate = data[start:start + total]
        try:
            frames.append(decode(candidate))
            offset = start + total
        except ValueError:
            rejected += 1
            offset = start + 1
