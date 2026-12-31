"""Compatibility import for the shared Raspberry Pi implementation."""
from raspberry_pi.ld19p import (
    Point,
    Decoder,
    crc8,
    decode_packet,
    main,
)

if __name__ == "__main__":
    main()
