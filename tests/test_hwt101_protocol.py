import unittest

from tools.hwt101_protocol import HWT101StreamParser, parse_frame, read_register


class Hwt101ProtocolTests(unittest.TestCase):
    def test_angle_frame(self):
        # Yaw raw = 16384 => 90 degrees; version word is 1.
        frame = bytes([0x55, 0x53, 0x00, 0x00, 0x00, 0x00, 0x00, 0x40, 0x01, 0x00])
        frame += bytes([sum(frame) & 0xFF])
        decoded = parse_frame(frame)
        self.assertAlmostEqual(decoded.yaw_deg, 90.0)

    def test_stream_resynchronizes_and_checks_checksum(self):
        frame = bytes([0x55, 0x52, 0, 0, 0, 0, 0, 0, 0, 0])
        frame += bytes([sum(frame) & 0xFF])
        parser = HWT101StreamParser()
        self.assertEqual(parser.feed(b"garbage" + frame[:4]), [])
        self.assertEqual(len(parser.feed(frame[4:])), 1)
        bad = bytearray(frame)
        bad[-1] ^= 1
        self.assertEqual(parser.feed(bad), [])

    def test_read_register_command(self):
        self.assertEqual(read_register(0x3F), bytes.fromhex("FF AA 27 3F 00"))


if __name__ == "__main__":
    unittest.main()
