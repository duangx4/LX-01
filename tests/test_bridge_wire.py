import unittest

from simulation.webots.mecanum.bridge_wire import decode, decode_motion, decode_stream, encode, encode_motion


class BridgeWireTests(unittest.TestCase):
    def test_roundtrip_and_crc(self):
        frame = encode(1, 17, 1234, b"\x01\x02\x03")
        self.assertEqual(decode(frame), {
            "type": 1, "seq": 17, "time_ms": 1234, "payload": b"\x01\x02\x03"
        })
        broken = bytearray(frame)
        broken[-1] ^= 1
        with self.assertRaisesRegex(ValueError, "crc"):
            decode(bytes(broken))

    def test_stream_handles_noise_fragment_and_bad_frame(self):
        first = encode(1, 1, 10, b"abc")
        second = encode(2, 2, 20)
        bad = bytearray(encode(3, 3, 30, b"bad"))
        bad[-1] ^= 0x80
        frames, trailing, rejected = decode_stream(b"noise" + first + bytes(bad) + second + b"\xA5")
        self.assertEqual(frames[0]["seq"], 1)
        self.assertEqual(frames[1]["seq"], 2)
        self.assertEqual(trailing, b"\xA5")
        self.assertEqual(rejected, 1)

    def test_limits_are_rejected(self):
        with self.assertRaises(ValueError):
            encode(1, 0, 0, b"x" * 33)
        with self.assertRaises(ValueError):
            encode(9, 0, 0)

    def test_candidate_motion_payload_is_bounded_and_little_endian(self):
        frame = encode_motion(8, 90, -120, 35, 1500)
        self.assertEqual(decode_motion(decode(frame)), (-120, 35, 1500))
        with self.assertRaises(ValueError):
            encode_motion(8, 90, 501, 0, 0)
        with self.assertRaises(ValueError):
            decode_motion({"type": 1, "payload": b"\x00" * 5})


if __name__ == "__main__":
    unittest.main()
