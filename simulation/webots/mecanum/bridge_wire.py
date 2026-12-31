"""Compatibility import for the shared Raspberry Pi implementation."""
from raspberry_pi.bridge_wire import (
    MAGIC,
    VERSION,
    MAX_PAYLOAD,
    HEADER,
    CRC,
    MOTION,
    encode,
    decode,
    encode_motion,
    decode_motion,
    decode_stream,
)
