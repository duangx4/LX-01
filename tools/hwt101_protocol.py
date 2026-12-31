"""HWT101 TTL/232 binary protocol helpers.

The sensor emits 11-byte frames beginning with 0x55.  This module is
intentionally hardware-independent so captured serial logs can be checked
before wiring the sensor to the STM32.
"""

from __future__ import annotations

from dataclasses import dataclass


FRAME_LEN = 11


def _i16(lo: int, hi: int) -> int:
    value = lo | (hi << 8)
    return value - 0x10000 if value & 0x8000 else value


def _check_byte(value: int) -> int:
    if not 0 <= value <= 0xFF:
        raise ValueError(f"byte out of range: {value}")
    return value


@dataclass(frozen=True)
class HWT101Frame:
    kind: int
    data: tuple[int, int, int, int]

    @property
    def gyro_z_raw(self) -> int | None:
        if self.kind != 0x52:
            return None
        return self.data[2] if self.data[2] < 0x8000 else self.data[2] - 0x10000

    @property
    def gyro_z_dps(self) -> float | None:
        if self.kind != 0x52:
            return None
        return self.gyro_z_raw / 32768.0 * 2000.0

    @property
    def yaw_deg(self) -> float | None:
        if self.kind != 0x53:
            return None
        raw = self.data[2] if self.data[2] < 0x8000 else self.data[2] - 0x10000
        return raw / 32768.0 * 180.0


def parse_frame(frame: bytes | bytearray | list[int]) -> HWT101Frame:
    raw = bytes(_check_byte(b) for b in frame)
    if len(raw) != FRAME_LEN:
        raise ValueError(f"HWT101 frame must be {FRAME_LEN} bytes, got {len(raw)}")
    if raw[0] != 0x55 or raw[1] not in (0x52, 0x53):
        raise ValueError("invalid HWT101 header/type")
    if sum(raw[:10]) & 0xFF != raw[10]:
        raise ValueError("HWT101 checksum mismatch")
    words = tuple(raw[i] | (raw[i + 1] << 8) for i in range(2, 10, 2))
    return HWT101Frame(raw[1], words)


class HWT101StreamParser:
    """Incrementally resynchronize and decode arbitrary serial chunks."""

    def __init__(self) -> None:
        self._buffer = bytearray()

    def feed(self, chunk: bytes | bytearray) -> list[HWT101Frame]:
        self._buffer.extend(chunk)
        frames: list[HWT101Frame] = []
        while len(self._buffer) >= FRAME_LEN:
            if self._buffer[0] != 0x55 or self._buffer[1] not in (0x52, 0x53):
                del self._buffer[0]
                continue
            candidate = bytes(self._buffer[:FRAME_LEN])
            try:
                frame = parse_frame(candidate)
            except ValueError:
                del self._buffer[0]
                continue
            del self._buffer[:FRAME_LEN]
            frames.append(frame)
        return frames


def command(register: int, value: int = 0) -> bytes:
    """Build FF AA ADDR DATA_L DATA_H command bytes."""
    if not 0 <= register <= 0xFF or not 0 <= value <= 0xFFFF:
        raise ValueError("register/value out of range")
    return bytes((0xFF, 0xAA, register, value & 0xFF, value >> 8))


def manual_zero_start() -> bytes:
    return command(0xA6, 0x0001)


def manual_zero_stop() -> bytes:
    return command(0xA6, 0x0004)


def set_output_rate(rate_code: int) -> bytes:
    return command(0x03, rate_code)


def set_baud(baud_code: int) -> bytes:
    return command(0x04, baud_code)


def unlock() -> bytes:
    return command(0x69, 0xB588)


def save() -> bytes:
    return command(0x00, 0x0000)


def read_register(register: int) -> bytes:
    return command(0x27, register)
