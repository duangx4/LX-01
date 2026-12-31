"""Use the Pi wire encoder as input to the deployed STM32 C implementation."""
import os
from pathlib import Path
import shutil
import struct
import subprocess
import tempfile
import unittest
import io
import math

from raspberry_pi.bridge_wire import WHEEL_REPORT, decode, encode, encode_motion
from raspberry_pi.drive import DriveLink
from raspberry_pi import self_test
from raspberry_pi.wheel_feedback import read_reports, body_increment


ROOT = Path(__file__).resolve().parents[1]
NODE_ORDER = (1, 3, 2, 4)
STOPS = [f"{n}/FE98006B" for n in NODE_ORDER]

# zdt-six-motion-20261218-170751.log: motor RPM and stationary counts in
# physical node order 1,2,3,4. Body commands and ideal increments are derived
# test inputs/expectations, not measurements of a vehicle on the floor.
INITIAL = (42707, 42517, -42727, -42693)
BENCH = (
    ((32, 0, 0), (8, 8, -8, -8), (51115, 50937, -51133, -51111), (30.65028, 0, -.01718)),
    ((-32, 0, 0), (-8, -8, 8, 8), (42719, 42525, -42747, -42693), (-30.61385, .01457, .01718)),
    ((0, 32, 0), (-8, 8, -8, 8), (34339, 50941, -51169, -34271), (.03279, 30.63935, -.15466)),
    ((0, -32, 0), (8, -8, 8, -8), (42741, 42541, -42765, -42685), (.01093, -30.62113, .03437)),
    ((0, 0, 150), (-8, -8, -8, -8), (34351, 34137, -51187, -51101), (.04008, -.00729, 144.49086)),
    ((0, 0, -150), (8, 8, 8, 8), (42755, 42517, -42781, -42683), (-.03643, -.01093, -144.38775)),
    ((16, 0, 0), (4, 4, -4, -4), (47053, 46853, -47069, -46993), (15.69492, .01457, -.15466)),
)


def feed(t, data):
    return "".join(f"byte {t} {b:02x}\n" for b in data)


def uart_arrivals(writes_ns):
    """Serialize Pi writes as 115200 8N1. Timestamp each stop bit in STM ticks."""
    line = 0  # ns * baud, so no rounding accumulates over the byte stream
    for ns, frame in writes_ns:
        line = max(line, ns * 115200)
        for byte in frame:
            line += 10 * 1_000_000_000
            yield line // (115200 * 1_000_000), bytes([byte])


def tick(t):
    """Command-only tests: supply a healthy wheel snapshot."""
    return f"unit {t}\n"


def checked_tick(t):
    """Integrated tests: use the per-wheel reports produced by the C poller."""
    return f"tick {t}\n"


def wheel_round(start, missing=None):
    commands = []
    for i, node in enumerate(NODE_ORDER):
        t = (start + 10*i) & 0xffffffff
        commands.append(f"poll {t}\n")
        if node != missing:
            commands.append(f"reply {(t+5) & 0xffffffff} {node<<8:x} 7 36 00 00 00 00 01 6B\n")
    commands.append(f"poll {(start+40) & 0xffffffff}\n")
    return "".join(commands)


class VirtualUart:
    timeout = 0

    def __init__(self, incoming=()):
        self.time = 0.
        self.writes = []
        self.incoming = list(incoming)
        self.buffer = b''

    def session(self):
        return DriveLink(self, clock=lambda: self.time, sleep=self.sleep)

    @property
    def in_waiting(self):
        while self.incoming and self.incoming[0][0] <= round(1000 * self.time):
            self.buffer += self.incoming.pop(0)[1]
        return len(self.buffer)

    def reset_input_buffer(self):
        self.read(self.in_waiting)

    def read(self, size):
        result, self.buffer = self.buffer[:size], self.buffer[size:]
        return result

    def sleep(self, seconds):
        self.time += seconds

    def write(self, frame):
        self.writes.append((round(1000 * self.time), frame))
        return len(frame)


def report(seq, stm_ms, *, valid=15, oldest=35, position=1):
    payload = bytes([valid, 0])
    for i, age in enumerate((oldest, 25, 15, 5)):
        if valid & (1 << i):
            payload += struct.pack('<BI', age, position)
        else:
            payload += struct.pack('<BI', 255, 0)
    return encode(WHEEL_REPORT, seq, stm_ms, payload)


class PiFeedbackTests(unittest.TestCase):
    start = [(240, report(0, 240)), (280, report(1, 280))]

    def test_empty_prebuffered_single_incomplete_or_batched_reports_never_start(self):
        first, second = self.start
        for events in ([], [(195, first[1]+second[1])], [first], [first, (280, second[1][:12])],
                       [(240, first[1]+second[1])], [first, (280, report(1, 280, valid=14))],
                       [first, (245, second[1])], [first, (280, report(1, 241))]):
            with self.subTest(events=events):
                uart = VirtualUart(events)
                with uart.session() as link, self.assertRaises(OSError):
                    link.drive_for((32, 0, 0), 300)
                self.assertEqual([decode(data)['type'] for _, data in uart.writes], [2, 2])

    def test_uart_cannot_be_used_as_an_offline_capture(self):
        uart = VirtualUart()
        with self.assertRaisesRegex(ValueError, 'regular file'):
            DriveLink(uart, capture=True)
        self.assertEqual(uart.writes, [])

    def test_fragmented_frames_across_sequence_and_timer_wrap(self):
        events = [(205, b'\x00\x01')]  # suffix of a frame cut during input reset
        for i in range(10):
            wire = report((0xffffffff+i) & 0xffffffff, (0xfffffff0+40*i) & 0xffffffff)
            events.extend([(235+40*i, wire[:7]), (240+40*i, wire[7:])])
        uart = VirtualUart(events)
        with uart.session() as link:
            self.assertEqual(link.drive_for((32, 0, 0), 300), 6)
        self.assertEqual([t for t, data in uart.writes if data[2] == 1], list(range(280, 580, 50)))
        self.assertEqual([decode(data)['seq'] for _, data in uart.writes], list(range(9)))
        self.assertEqual((uart.writes[-1][0], uart.writes[-1][1][2]), (580, 2))

    def test_fault_before_next_refresh_stops_immediately_without_resuming(self):
        frame = report(2, 320)
        faults = {
            'crc': frame[:-1]+bytes([frame[-1] ^ 1]), 'gap': report(3, 320),
            'repeated seq': report(1, 320), 'repeated time': report(2, 280),
            'reboot': report(0, 10), 'backward time': report(2, 279),
            'encoder reset': report(2, 320, position=10000), 'expired': report(2, 320, oldest=101),
            'noise': b'\x01', 'wrong type': encode(2, 2, 320), 'backlog': frame+report(3, 360),
            'malformed': encode(WHEEL_REPORT, 2, 320, b'\x0f\x00'),
        }
        for wheel in range(4):
            faults[f'missing {wheel}'] = report(2, 320, valid=15 ^ (1 << wheel))
        for name, bad in faults.items():
            with self.subTest(fault=name):
                uart = VirtualUart(self.start + [(320, bad), (360, report(3, 360))])
                with uart.session() as link, self.assertRaises((ValueError, OSError)):
                    link.drive_for((32, 0, 0), 300)
                self.assertEqual([(t, decode(data)['type']) for t, data in uart.writes],
                                 [(200, 2), (280, 2), (280, 1), (320, 2)])

    def test_old_partial_or_queued_frame_cannot_revive_expired_feedback(self):
        next_frame = report(2, 320)
        for events in ([(300, next_frame[:15]), (345, next_frame[15:])], [(345, next_frame)]):
            with self.subTest(events=events):
                uart = VirtualUart(self.start + events)
                with uart.session() as link, self.assertRaises(TimeoutError):
                    link.drive_for((32, 0, 0), 300)
                self.assertEqual([(t, data[2]) for t, data in uart.writes[-2:]], [(330, 1), (345, 2)])

    def test_every_single_bit_feedback_error_stops_before_the_next_refresh(self):
        frame = report(2, 320)
        for bit in range(8*len(frame)):
            bad = bytearray(frame)
            bad[bit//8] ^= 1 << (bit % 8)
            for split in (0, 12, 37):
                with self.subTest(bit=bit, split=split):
                    uart = VirtualUart(self.start + [(315, bad[:split]), (320, bad[split:]),
                                                    (360, report(3, 360))])
                    with uart.session() as link, self.assertRaises(OSError):
                        link.drive_for((32, 0, 0), 300)
                    self.assertEqual([data[2] for _, data in uart.writes], [2, 2, 1, 2])
                    self.assertLessEqual(uart.writes[-1][0], 320)

    def test_bad_header_and_partly_batched_feedback_disarm_at_first_evidence(self):
        frame = report(2, 320)
        for chunks in ([(320, b'\xa5\x02')], [(320, b'\xa5\x01\x03')],
                       [(320, frame[:11] + b'\x17')],
                       [(315, frame[:5]), (320, frame[5:] + b'\xa5')]):
            uart = VirtualUart(self.start + chunks)
            with self.subTest(chunks=chunks), uart.session() as link, self.assertRaises(OSError):
                link.drive_for((32, 0, 0), 300)
            self.assertEqual([(t, data[2]) for t, data in uart.writes[-2:]], [(280, 1), (320, 2)])

    def test_short_motion_write_aborts_with_stop(self):
        class ShortWrite(VirtualUart):
            def write(self, data):
                n = super().write(data)
                return n-1 if data[2] == 1 else n

        uart = ShortWrite(self.start)
        with uart.session() as link, self.assertRaisesRegex(OSError, 'short'):
            link.drive_for((32, 0, 0), 300)
        self.assertEqual([data[2] for _, data in uart.writes], [2, 2, 1, 2])

    def test_read_failure_and_stall_cannot_refresh_motion(self):
        for mode in ('short', 'delayed', 'disconnect'):
            class FailedRead(VirtualUart):
                def read(self, size):
                    data = super().read(size)
                    if self.time < .31:
                        return data
                    if mode == 'delayed':
                        self.sleep(.1)
                        return data
                    if mode == 'disconnect':
                        raise OSError('serial disconnected')
                    return data[:-1]

            uart = FailedRead(self.start + [(320, report(2, 320))])
            with self.subTest(mode=mode), uart.session() as link, self.assertRaises(OSError):
                link.drive_for((32, 0, 0), 300)
            self.assertEqual([data[2] for _, data in uart.writes], [2, 2, 1, 2])


class ChassisReplay(unittest.TestCase):
    # The harness stays here even when validating extracted delivery sources.
    source = ROOT / 'firmware/vehicle'

    @classmethod
    def setUpClass(cls):
        compiler = (os.environ.get("CC") or shutil.which("cc") or shutil.which("gcc")
                    or shutil.which("cl"))
        if not compiler:
            raise unittest.SkipTest("Run with a native GCC/Clang or Visual Studio developer shell")
        tmp = tempfile.TemporaryDirectory()
        cls.addClassCleanup(tmp.cleanup)
        cls.exe = Path(tmp.name) / ("chassis.exe" if os.name == "nt" else "chassis")
        car = cls.source
        sources = [car / "Src" / (name + ".c") for name in (
            "bridge_wire", "bridge_rx", "vehicle_motion_safety", "vehicle_drive_mix",
            "vehicle_zdt_adapter", "vehicle_zdt_frame", "vehicle_drive_pipeline", "vehicle_chassis",
            "diag_protocol", "wheel_feedback")]
        sources.append(ROOT / 'firmware/vehicle/tests/chassis_replay.c')
        if Path(compiler).stem.lower() == "cl":
            args = ["/nologo", "/std:c11", "/W4", "/WX", "/D_CRT_SECURE_NO_WARNINGS",
                    "/I" + str(car / "Inc"), *sources, "/Fe:" + str(cls.exe)]
        else:
            args = ["-std=c99", "-Wall", "-Wextra", "-Werror", "-I", str(car / "Inc"),
                    *sources, "-o", cls.exe]
        subprocess.run([compiler, *args], check=True, cwd=tmp.name)

    def replay(self, *commands):
        p = subprocess.run([self.exe], input=checked_tick(0) + "".join(commands),
                           text=True, capture_output=True, check=True)
        startup, *outputs = [line.split() for line in p.stdout.splitlines()]
        self.assertEqual(startup, [*STOPS, "OK"])
        return outputs

    def armed(self, *commands, start=0, seq=0):
        stop, *outputs = self.replay(feed(start, encode(2, seq, start)), tick(start), *commands)
        self.assertEqual(stop, [*STOPS, "OK"])
        return outputs

    def motor_rpm(self, row):
        self.assertEqual(row[-1], "OK")
        self.assertEqual(len(row), 5)
        speeds = []
        for node, frame in zip(NODE_ORDER, row):
            address, payload = frame.split("/")
            self.assertEqual(int(address), node)
            if payload == "FE98006B":
                speeds.append(0)
            else:
                self.assertRegex(payload, r"^F60[01]00[0-9A-F]{2}0A006B$")
                rpm = int(payload[4:8], 16)
                self.assertTrue(1 <= rpm <= 20)
                speeds.append(-rpm if payload[3] == "1" else rpm)
        return tuple(speeds)

    def test_pi_axes_use_measured_node_order_and_forward_polarity(self):
        for vx, vy, wz, signs in [(40, 0, 0, [0, 1, 0, 1]),
                                   (0, 40, 0, [1, 1, 0, 0]),
                                   (0, 0, 190, [1, 1, 1, 1])]:
            with self.subTest(body=(vx, vy, wz)):
                *_, frames = self.armed(feed(0, encode_motion(1, 0, vx, vy, wz)),
                                        *(tick(t) for t in range(0, 120, 20)),
                                        feed(120, encode_motion(2, 120, vx, vy, wz)),
                                        *(tick(t) for t in range(120, 181, 20)))
                self.assertEqual(frames, [f"{n}/F6{s:02X}000A0A006B"
                                         for n, s in zip(NODE_ORDER, signs)] + ["OK"])

    def test_watchdog_uses_byte_arrival_not_pi_time_and_works_across_wrap(self):
        arrival = 0xFFFFFFF0
        frame = encode_motion(8, 9999, 500, 0, 0)
        start, fresh, expired = self.armed(feed(arrival, frame), tick(arrival),
                                          tick(144), tick(145), start=arrival, seq=7)
        self.assertEqual(self.motor_rpm(start), (1, -1, 1, -1))
        self.assertEqual(self.motor_rpm(fresh), (2, -2, 2, -2))
        self.assertEqual(expired, [*STOPS, "OK"])
        stale, = self.armed(feed(4, frame), tick(165), seq=7)
        self.assertEqual(stale, [*STOPS, "OK"])

    def test_faults_replace_motion_with_four_stops(self):
        motion = encode_motion(8, 10, 40, 0, 0)
        broken = motion[:-1] + bytes([motion[-1] ^ 1])
        for label, bad in (("duplicate", motion), ("bad_crc", broken), ("stop", encode(2, 9, 0)),
                           ("heartbeat", encode(3, 9, 0)), ("bounds", encode(1, 9, 0, b"\xff\x7f" * 3)),
                           ("malformed_stop", encode(2, 9, 0, b"x"))):
            with self.subTest(label=label):
                start, stop = self.armed(feed(3, motion), tick(3), feed(4, bad), tick(4), seq=7)
                self.assertIn("/F6", start[0])
                self.assertEqual(stop, [*STOPS, "OK"])
        _, stop = self.armed(feed(3, motion), tick(3), "uartfault 4\n", tick(4), seq=7)
        self.assertEqual(stop, [*STOPS, "OK"])

    def test_every_single_bit_error_in_motion_or_stop_disarms_on_receipt(self):
        # One process, independent sessions. Never accept a later valid speed
        # as recovery from a damaged STOP, including bad sync and length bytes.
        cases, commands = [], []
        for frame in (encode(2, 2, 51), encode_motion(2, 51, 32, 0, 0)):
            for bit in range(8*len(frame)):
                altered = bytearray(frame)
                altered[bit//8] ^= 1 << (bit % 8)
                start = len(cases) * 500
                cases.append((frame[2], bit))
                commands.extend((feed(start, encode(2, 0, 0)), tick(start),
                                 feed(start+1, encode_motion(1, 1, 32, 0, 0)), tick(start+1),
                                 feed(start+51, altered), tick(start+51),
                                 feed(start+101, encode_motion(3, 101, 32, 0, 0)), tick(start+101)))
        rows = self.replay(*commands)
        self.assertEqual(len(rows), 4*len(cases))
        for i, (kind, bit) in enumerate(cases):
            with self.subTest(kind=kind, bit=bit):
                armed, moving, stopped, blocked = rows[4*i:4*i+4]
                self.assertEqual(self.motor_rpm(moving), (1, -1, 1, -1))
                self.assertEqual([armed, stopped, blocked], [[*STOPS, 'OK']]*3)

    def test_noise_or_skipped_motion_sequence_requires_a_new_stop(self):
        for damaged in (b'\x00', b'\x7e\xff', encode_motion(3, 51, 32, 0, 0)):
            with self.subTest(damaged=damaged):
                moving, stopped, blocked, reset, resumed = self.armed(
                    feed(1, encode_motion(1, 1, 32, 0, 0)), tick(1),
                    feed(51, damaged), tick(51), feed(101, encode_motion(4, 101, 32, 0, 0)), tick(101),
                    feed(102, encode(2, 7, 102)), tick(102), feed(103, encode_motion(8, 103, 32, 0, 0)), tick(103))
                self.assertEqual(self.motor_rpm(moving), (1, -1, 1, -1))
                self.assertEqual([stopped, blocked, reset], [[*STOPS, 'OK']]*3)
                self.assertEqual(resumed, moving)
        skipped, = self.armed(feed(1, encode_motion(2, 1, 32, 0, 0)), tick(1))
        self.assertEqual(skipped, [*STOPS, 'OK'])

    def test_partial_rx_expires_after_one_output_period_across_wrap(self):
        for start in (0, 0xffffffed):
            def ms(dt):
                return (start + dt) & 0xffffffff

            move = encode_motion(2, 10, 32, 0, 0)
            first = [feed(start, encode_motion(1, 0, 32, 0, 0)), tick(start), feed(ms(10), move[:-1])]
            with self.subTest(start=start):
                _, valid = self.armed(*first, feed(ms(30), move[-1:]), tick(ms(30)), start=start)
                self.assertEqual(self.motor_rpm(valid), (2, -2, 2, -2))
                _, stopped = self.armed(*first, tick(ms(31)), start=start)
                self.assertEqual(stopped, [*STOPS, 'OK'])
                _, late = self.armed(*first, feed(ms(31), move[-1:]), tick(ms(31)), start=start)
                self.assertEqual(late, [*STOPS, 'OK'])

    def test_restart_requires_idle_stop_and_sequence_can_wrap(self):
        move = lambda seq: encode_motion(seq, 0, 40, 0, 0)
        _, duplicate, stale, reset, fresh = self.armed(
            feed(10, move(99)), tick(10), feed(12, move(1)), tick(12),
            feed(180, move(1)), tick(180), feed(220, encode(2, 0, 0)), tick(220),
            feed(221, move(1)), tick(221), seq=98)
        self.assertEqual([duplicate, stale, reset], [[*STOPS, "OK"]] * 3)
        self.assertIn("/F6", fresh[0])
        before, after = self.armed(feed(0, move(0xFFFFFFFF)), tick(0), feed(20, move(0)), tick(20),
                                   seq=0xFFFFFFFE)
        self.assertEqual(self.motor_rpm(before), (1, -1, 1, -1))
        self.assertEqual(self.motor_rpm(after), (2, -2, 2, -2))

    def test_partial_can_failure_stops_every_node_and_drops_old_command(self):
        move = encode_motion(3, 0, 40, 0, 0)
        for i, node in enumerate(NODE_ORDER):
            with self.subTest(node=node):
                failed, retry, stopped, idle, blocked, reset, resumed = self.armed(
                    f'failnode {node}\n', feed(1, move), tick(1), tick(5), 'failnode 0\n',
                    tick(10), tick(30), feed(35, encode_motion(4, 35, 40, 0, 0)), tick(35),
                    feed(40, encode(2, 5, 40)), tick(40), feed(41, encode_motion(6, 41, 40, 0, 0)), tick(41), seq=2)
                self.assertEqual(failed[-5:], [*STOPS, 'FAIL'])
                self.assertEqual(failed[:-5], resumed[:i+1])
                self.assertEqual(retry, [*STOPS, 'FAIL'])
                self.assertEqual([stopped, blocked, reset], [[*STOPS, 'OK']]*3)
                self.assertEqual(idle, ['OK'])
                self.assertEqual(self.motor_rpm(resumed), (1, -1, 1, -1))

    def test_failed_stop_still_attempts_all_four_and_prevents_motion_after_recovery(self):
        for node in NODE_ORDER:
            with self.subTest(node=node):
                start, failed, retry, blocked, idle, reset, resumed = self.armed(
                    feed(1, encode_motion(1, 1, 32, 0, 0)), tick(1), f'failnode {node}\n',
                    feed(2, encode(2, 2, 2)), tick(2), tick(3), 'failnode 0\n',
                    feed(4, encode_motion(3, 4, 32, 0, 0)), tick(4), tick(24),
                    feed(25, encode(2, 4, 25)), tick(25), feed(26, encode_motion(5, 26, 32, 0, 0)), tick(26))
                self.assertEqual([failed, retry], [[*STOPS, 'FAIL']]*2)
                self.assertEqual([blocked, reset], [[*STOPS, 'OK']]*2)
                self.assertEqual(idle, ['OK'])
                self.assertEqual(self.motor_rpm(start), (1, -1, 1, -1))
                self.assertEqual(resumed, start)

    def test_power_on_timeout_and_truncated_motion_require_explicit_stop(self):
        move = encode_motion(1, 0, 32, 0, 0)
        blocked, zero, blocked_again = self.replay(
            feed(0, move), tick(0), feed(1, encode_motion(2, 1, 0, 0, 0)), tick(1),
            feed(2, encode_motion(3, 2, 32, 0, 0)), tick(2))
        self.assertEqual([blocked, zero, blocked_again], [[*STOPS, "OK"]] * 3)
        next_move = encode_motion(2, 1, 32, 0, 0)
        start, timeout, tail, blocked, stop, resumed = self.armed(
            feed(0, move), tick(0), feed(50, next_move[:-1]), tick(161),
            feed(220, next_move[-1:]), tick(220), feed(230, next_move), tick(230),
            feed(430, encode(2, 0, 0)), tick(430), feed(431, move), tick(431))
        self.assertEqual(self.motor_rpm(start), (1, -1, 1, -1))
        self.assertEqual([timeout, blocked, stop], [[*STOPS, "OK"]] * 3)
        self.assertEqual(tail, ["OK"])
        self.assertEqual(resumed, start)
        # Also expire partial input when the main loop did not tick during the gap.
        _, rejected, idle = self.armed(feed(0, move), tick(0), feed(1, next_move[:10]),
                                      feed(200, next_move[10:]), tick(200), tick(201))
        self.assertEqual(rejected, [*STOPS, "OK"])
        self.assertEqual(idle, ["OK"])

    def test_ramp_limits_reversal_and_stop_bypasses_output_period(self):
        commands = []
        for t in range(0, 1240, 20):
            if t % 100 == 0:
                speed = 500 if t < 400 else -500
                commands.append(feed(t, encode_motion(t//100+1, t, speed, 0, 0)))
            commands.extend((tick(t), tick(t+1)))
        rows = self.armed(*commands, feed(1222, encode(2, 14, 1222)), tick(1222),
                          feed(1223, encode_motion(15, 1223, 500, 0, 0)), tick(1223))
        expected = [*range(1, 21), *range(19, -21, -1), -20, -20]
        self.assertEqual([self.motor_rpm(row) for row in rows[:-2:2]],
                         [(r, -r, r, -r) for r in expected])
        self.assertEqual(rows[1:-2:2], [["OK"]] * len(expected))
        self.assertEqual(rows[-2], [*STOPS, "OK"])
        self.assertEqual(self.motor_rpm(rows[-1]), (1, -1, 1, -1))

    def test_combined_motion_scales_together_and_sub_rpm_stops(self):
        # 500:250 translation gives 1:3 wheel speeds, even at the common cap.
        commands = []
        for t in range(0, 400, 20):
            if t % 100 == 0:
                commands.append(feed(t, encode_motion(t//100+1, t, 500, 250, 0)))
            commands.append(tick(t))
        *ramp, stop = self.armed(*commands, feed(381, encode_motion(5, 381, 1, 0, 0)), tick(381))
        for step, row in enumerate(ramp, 1):
            fl, fr, rl, rr = self.motor_rpm(row)
            self.assertEqual((fr, rl, rr), (-step, step, -fl))
            self.assertLessEqual(abs(fl - step * 7 / 20), 1)
        self.assertEqual(self.motor_rpm(ramp[-1]), (7, -20, 20, -7))
        self.assertEqual(stop, [*STOPS, "OK"])

    def poll_reports(self, count, start=0):
        # Keep the C poller running across all rounds, including long RX tests.
        commands = ''.join(wheel_round(start + 40*i) for i in range(count))
        rows = subprocess.run([self.exe], input=commands, text=True,
                              capture_output=True, check=True).stdout.splitlines()
        frames = [bytes.fromhex(line.split()[0][7:]) for line in rows if line.startswith(' REPORT/')]
        self.assertEqual(len(frames), count)
        return frames

    def pi_uart(self, through_ms):
        # Same 10 ms slots and 5 ms wheel reply delay as the command replay.
        frames = self.poll_reports((through_ms-200)//40, 200)
        return VirtualUart((240 + 40*i, frame) for i, frame in enumerate(frames))

    def test_installed_self_test_uses_bench_targets_and_real_c_poller_bytes(self):
        self.assertEqual(self_test.VELOCITIES, tuple(row[0] for row in BENCH))
        self.assertEqual(self_test._reports(), self.poll_reports(27, 200))

    def run_commands(self, writes, end_ms, *, dynamic=True):
        commands = ['plant 160\n'] if dynamic else []
        output_times = []
        incoming = {}
        for sent, frame in writes:
            incoming.setdefault(sent, []).append(frame)
        for t in range(160, end_ms+1):
            for frame in incoming.get(t, ()):
                commands.extend((feed(t, frame), checked_tick(t)))
                output_times.append(t)
            if t >= 200:
                commands.append(checked_tick(t))
                output_times.append(t)
            if t % 10 == 0:
                commands.append(f'poll {t}\n')
                output_times.append(t)
            elif t % 10 == 5:
                node = NODE_ORDER[(t//10) % 4]
                commands.append(f'sample {t}\n' if dynamic else
                                f'reply {t} {node<<8:x} 7 36 00 00 00 00 01 6B\n')
        rows = self.replay(*commands)
        outputs = [(t, row) for t, row in zip(output_times, rows, strict=True) if len(row) == 5]
        feedback = b''.join(bytes.fromhex(r[0][7:]) for r in rows if r[0].startswith('REPORT/'))
        return outputs, list(read_reports(io.BytesIO(feedback)))

    def virtual_drive(self, velocity=(32, 0, 0), *, inject=None, end=700, origin=0,
                      drop=(), pause=(), changes=None):
        """Drive the actual C loop, including feedback, on a wrapping 1 ms clock."""
        commands = [f'plant {origin}\n']
        times = []
        seq = 0
        for elapsed in range(end+1):
            t = (origin + elapsed) & 0xffffffff
            if inject and elapsed in inject:
                # Integrate the preceding interval before changing shaft/encoder state.
                commands.append(f'advance {t}\n')
                commands.append(inject[elapsed] + '\n')
            if changes and elapsed in changes:
                velocity = changes[elapsed]
            if elapsed == 50 or elapsed >= 60 and (elapsed-60) % 50 == 0:
                data = encode(2, seq, t) if elapsed == 50 or velocity is None else encode_motion(seq, t, *velocity)
                commands.append(feed(t, data))
                seq += 1
            commands.append(checked_tick(t))
            times.append(elapsed)
            if elapsed not in pause:
                if elapsed % 10 == 0:
                    commands.append(f'poll {t}\n')
                    times.append(elapsed)
                elif elapsed % 10 == 5 and elapsed not in drop:
                    commands.append(f'sample {t}\n')
        rows = self.replay(*commands, f'inspect {t}\n')
        shaft = rows.pop()
        faults = rows.pop()
        self.assertEqual(shaft[0], 'SHAFT')
        self.assertEqual(faults[0], 'FAULTS')
        outputs, feedback = {}, bytearray()
        for elapsed, row in zip(times, rows, strict=True):
            if row[0].startswith('REPORT/'):
                feedback.extend(bytes.fromhex(row[0][7:]))
            elif len(row) >= 5:
                outputs[elapsed] = row
        return outputs, list(read_reports(io.BytesIO(feedback))), tuple(map(int, shaft[1:])), int(faults[1])

    def test_virtual_motor_stall_or_frozen_feedback_latches_each_wheel(self):
        for mode in ('jam', 'freeze'):
            for node in NODE_ORDER:
                with self.subTest(mode=mode, node=node):
                    out, reports, shaft, faults = self.virtual_drive(
                        inject={0: f'{mode} {node}', 400: f'{mode} 0', 401: 'reopen 401'},
                        origin=0xffffff00 if mode == 'freeze' else 0,
                        changes={460: None, 510: (32, 0, 0)})
                    self.assertEqual(self.motor_rpm(out[60]), (1, -1, 1, -1))
                    self.assertTrue(all(None not in r.counts for r in reports))
                    self.assertEqual(reports[7].counts[NODE_ORDER.index(node)], 0)
                    self.assertEqual(shaft[node-1] == 0, mode == 'jam')
                    self.assertEqual(faults, 1 << NODE_ORDER.index(node))
                    self.assertEqual(out.get(321), [*STOPS, 'OK'])
                    self.assertFalse(any(t > 321 and row != [*STOPS, 'OK'] for t, row in out.items()))

    def test_virtual_progress_requires_four_counts_in_commanded_direction(self):
        # Replace the FL sample of the 320 ms report. The other wheels move normally.
        for count in (-20, 3, 4):
            with self.subTest(count=count):
                reply = f'reply 285 100 7 36 {int(count < 0)} 00 00 00 {abs(count):02x} 6B'
                out, reports, _, faults = self.virtual_drive(
                    inject={0: 'jam 1', 285: reply}, drop={285}, end=340)
                self.assertEqual(reports[-1].counts[0], count)
                if count == 4:
                    self.assertEqual(faults, 0)
                    self.assertEqual(self.motor_rpm(out[340]), (8, -8, 8, -8))
                else:
                    self.assertEqual(faults, 1)
                    self.assertEqual(out[321], [*STOPS, 'OK'])

    def test_virtual_stall_while_moving_uses_last_progress_not_start_time(self):
        # FL last moves between samples at 165 and 205. Its progress is
        # observed at 241; the next 240 ms deadline is evaluated at 481.
        for mode in ('jam', 'freeze'):
            with self.subTest(mode=mode):
                inject = {200: f'{mode} 1'}
                out, reports, _, faults = self.virtual_drive(inject=inject)
                self.assertGreater(reports[5].counts[0], reports[4].counts[0])
                self.assertEqual(reports[5].counts[0], reports[11].counts[0])
                self.assertEqual(self.motor_rpm(out[480]), (8, -8, 8, -8))
                self.assertEqual(out[481], [*STOPS, 'OK'])
                self.assertEqual(faults, 1)
                inject[440] = f'{mode} 0'
                out, reports, _, faults = self.virtual_drive(inject=inject)
                self.assertGreater(reports[11].counts[0], reports[5].counts[0])
                self.assertEqual(faults, 0)
                self.assertEqual(self.motor_rpm(out[700]), (8, -8, 8, -8))

    def test_virtual_zero_wheels_low_rpm_and_reversals_do_not_latch(self):
        for velocity, expected in [((4, 0, 0), (1, -1, 1, -1)),
                                   ((16, 16, 0), (0, -8, 8, 0)),
                                   ((0, 0, 150), (-8, -8, -8, -8))]:
            with self.subTest(velocity=velocity):
                out, reports, _, faults = self.virtual_drive(
                    velocity, changes={410: tuple(-v for v in velocity)}, end=1000)
                self.assertEqual(faults, 0)
                self.assertEqual(self.motor_rpm(out[400]), expected)
                self.assertEqual(self.motor_rpm(out[1000]), tuple(-v for v in expected))
                self.assertTrue(all(body_increment(a, b, b.received_ms) is not None
                                    for a, b in zip(reports, reports[1:])))

    def test_virtual_dropped_reply_and_stale_round_block_automatic_recovery(self):
        for i, node in enumerate(NODE_ORDER):
            with self.subTest(node=node):
                out, reports, _, faults = self.virtual_drive(drop={85 + i*10})
                self.assertEqual(reports[2].counts[i], None)
                self.assertNotIn(None, reports[-1].counts)
                self.assertEqual(faults, 0)  # Link fault, not a mechanical latch.
                self.assertEqual(out[121], [*STOPS, 'OK'])
                self.assertTrue(all(row == [*STOPS, 'OK'] for t, row in out.items() if t >= 121))
        out, _, _, _ = self.virtual_drive(pause=range(80, 220), origin=0xffffffc0)
        self.assertEqual(self.motor_rpm(out[100]), (3, -3, 3, -3))
        self.assertEqual(out[106], [*STOPS, 'OK'])  # oldest completed sample at 5 ms
        self.assertTrue(all(row == [*STOPS, 'OK'] for t, row in out.items() if t >= 106))

    def test_estop_retries_failed_node_and_blocks_stop_motion_reopen(self):
        out, reports, _, faults = self.virtual_drive(
            inject={137: 'failnode 3\nestop 137', 140: 'failnode 0\nreopen 140'},
            changes={210: None, 260: (32, 0, 0)})
        self.assertEqual(faults, 0x10)
        self.assertEqual(self.motor_rpm(out[120]), (4, -4, 4, -4))
        for t in (137, 138, 139):
            self.assertEqual(out[t], [*STOPS, 'FAIL'])
        self.assertEqual(out[140], [*STOPS, 'OK'])
        self.assertEqual(max(out), 140)
        self.assertEqual(reports[-1].counts, reports[-2].counts)

    def test_reset_after_estop_needs_new_complete_round_stop_and_motion(self):
        out, _, _, faults = self.virtual_drive(
            inject={137: 'estop 137', 200: 'reset 200'},
            changes={210: None, 260: (32, 0, 0), 310: None, 360: (32, 0, 0)})
        self.assertEqual(faults, 0)
        for t in (137, 200, 210, 260, 310):
            self.assertEqual(out[t], [*STOPS, 'OK'])
        self.assertTrue(all(row == [*STOPS, 'OK'] for t, row in out.items() if 137 <= t < 360))
        self.assertEqual(self.motor_rpm(out[360]), (1, -1, 1, -1))

    def test_serialized_stop_and_motion_wait_for_crc_and_respect_watchdog(self):
        uart = self.pi_uart(600)
        with uart.session() as link:
            self.assertEqual(link.drive_for((32, 0, 0), 300), 6)
        writes = [(t*1_000_000, data) for t, data in uart.writes]
        arrivals = list(uart_arrivals(writes))
        # At 280 ms the second STOP and first motion are queued together.
        # The final CRC bytes arrive at +1.389 and +3.299 ms respectively.
        self.assertEqual([arrivals[i][0] for i in (15, 31, 53, -17, -1)], [201, 281, 283, 531, 581])
        for lost_bytes, stop_at in ((0, 581), (1, 601), (15, 601), (16, 692)):
            with self.subTest(lost_bytes=lost_bytes):
                # A partial STOP times out 21 ms after its first byte. A
                # completely missing STOP leaves only the 161 ms watchdog.
                retained = arrivals[:len(arrivals)-lost_bytes]
                outputs, _ = self.run_commands(retained, stop_at+1)
                self.assertEqual([t for t, _ in outputs], [201, 281, *range(283, stop_at, 20), stop_at])
                self.assertEqual([outputs[i][1] for i in (0, 1, -1)], [[*STOPS, 'OK']]*3)
                self.assertEqual(self.motor_rpm(outputs[2][1]), (1, -1, 1, -1))
                self.assertEqual(self.motor_rpm(outputs[-2][1]), (8, -8, 8, -8))

    def test_feedback_loss_when_the_requested_stop_is_damaged_or_lost_too(self):
        # The relative phase of 40 ms reports and 50 ms refreshes repeats
        # after five reports. CAN and local F405 polling stay healthy here.
        for last_rx in range(280, 480, 40):
            uart = self.pi_uart(last_rx)
            with uart.session() as link, self.assertRaisesRegex(TimeoutError, 'stale'):
                link.drive_for((32, 0, 0), 1000)
            sent, stop = uart.writes[-1]
            self.assertEqual((sent, decode(stop)['type']), (last_rx+65, 2))
            arrivals = list(uart_arrivals((ms*1_000_000, data) for ms, data in uart.writes))
            last_speed = arrivals[-len(stop)-1][0]
            for received, expected in ((16, sent+1), (8, sent+21), (0, last_speed+161)):
                with self.subTest(last_rx=last_rx, stop_bytes=received):
                    kept = arrivals[:len(arrivals)-len(stop)+received]
                    outputs, reports = self.run_commands(kept, expected+200)
                    _, _, *remaining = outputs
                    moving = [(t, row) for t, row in remaining if row != [*STOPS, 'OK']]
                    self.assertTrue(moving)
                    self.assertEqual([t for t, _ in moving], list(range(283, expected, 20)))
                    self.assertEqual(remaining[len(moving)], (expected, [*STOPS, 'OK']))
                    self.assertTrue(all(r == [*STOPS, 'OK'] for _, r in remaining[len(moving):]))
                    self.assertGreater(reports[-1].time_ms, expected)
                    self.assertTrue(all(None not in r.counts for r in reports))
                    self.assertGreater(reports[-1].counts[0], 0)
                    self.assertEqual(reports[-1].counts, reports[-2].counts)

    def test_pi_drive_stream_reaches_all_seven_bench_targets_and_stops(self):
        for velocity, motor, _, _ in BENCH:
            with self.subTest(velocity=velocity):
                uart = self.pi_uart(1280)
                with uart.session() as link:
                    self.assertEqual(link.drive_for(velocity, 1000), 20)
                outputs, reports = self.run_commands(uart.writes, 1360)
                self.assertEqual([t for t, _ in outputs], [200, 280, *range(280, 1280, 20), 1280])
                initial, armed, *motion, final = [row for _, row in outputs]
                self.assertEqual(initial, [*STOPS, "OK"])
                self.assertEqual(armed, initial)
                self.assertEqual(final, initial)
                emitted = [self.motor_rpm(row) for row in motion]
                self.assertEqual(len(emitted), 50)
                for step, row in enumerate(emitted, 1):
                    expected = tuple(max(-step, min(step, motor[n-1])) for n in NODE_ORDER)
                    self.assertEqual(row, expected)
                # Independent integral of 50 equal 20 ms RPM intervals, in CAN slot order.
                counts = tuple(math.trunc(sum(max(-k, min(k, motor[n-1])) for k in range(1, 51))
                                          * 65536 / 3000) for n in NODE_ORDER)
                self.assertEqual(reports[-1].counts, counts)
                self.assertEqual(reports[-2].counts, counts)

    def test_pi_rx_loss_stops_c_while_can_and_pi_tx_are_healthy(self):
        uart = self.pi_uart(320)
        with uart.session() as link:
            with self.assertRaisesRegex(TimeoutError, 'stale'):
                link.drive_for((32, 0, 0), 300)
            with self.assertRaisesRegex(OSError, 'new DriveLink'):
                link.drive_for((32, 0, 0), 300)
        # Last complete round at 320, oldest age 35, first byte bounded by
        # the preceding poll at 315. Age 100 at 380, first failed poll at 385.
        self.assertEqual([(t, data[2]) for t, data in uart.writes],
                         [(200, 2), (280, 2), (280, 1), (330, 1), (380, 1), (385, 2)])
        outputs, reports = self.run_commands(uart.writes, 600, dynamic=False)
        # C output includes the 200 ms warm-up report, before the Pi's two fresh rounds.
        self.assertEqual([r.time_ms for r in reports], list(range(200, 601, 40)))
        self.assertTrue(all(r.counts == (1, 1, 1, 1) for r in reports))
        # The Pi STOP reaches C at 385; 161 ms after that last command the
        # independent F405 watchdog requests stops again and disarms.
        self.assertEqual([t for t, _ in outputs], [200, 280, *range(280, 381, 20), 385, 546])
        initial, armed, *motion, final, watchdog = [row for _, row in outputs]
        self.assertEqual([initial, armed, final, watchdog], [[*STOPS, 'OK']] * 4)
        self.assertEqual([self.motor_rpm(row)[0] for row in motion], list(range(1, 7)))

    def test_bench_endpoints_through_c_poll_and_pi_odometry(self):
        # Only the eight stopped snapshots were recorded. Interpolate 25 slots
        # per second to test the live decoder; never pass a 1 s jump as 40 ms.
        samples = [INITIAL]
        for _, _, end, _ in BENCH:
            start = samples[-1]
            for step in range(1, 26):
                samples.append(tuple(a + round((b-a)*step/25) for a, b in zip(start, end)))
        commands = []
        for cycle, counts in enumerate(samples):
            for i, node in enumerate(NODE_ORDER):
                t = cycle*40 + i*10
                value = counts[node-1]
                raw = bytes([0x36, int(value < 0)]) + abs(value).to_bytes(4, "big") + b"\x6b"
                commands.extend((f"poll {t}\n", f"reply {t+6} {node<<8:x} 7 {raw.hex(' ')}\n"))
        out = self.replay(*commands, f"poll {40*len(samples)}\n")
        data = b"".join(bytes.fromhex(row[0][7:]) for row in out if row[0].startswith("REPORT/"))
        reports = list(read_reports(io.BytesIO(data)))
        self.assertEqual(len(reports), len(samples))
        for report, counts in zip(reports, samples):
            self.assertEqual(report.counts, tuple(counts[n-1] for n in NODE_ORDER))
        for index, (velocity, _, _, expected) in enumerate(BENCH):
            with self.subTest(velocity=velocity):
                segment = reports[index*25:index*25+26]
                increments = [body_increment(a, b, b.received_ms) for a, b in zip(segment, segment[1:])]
                self.assertNotIn(None, increments)
                for axis, target in zip(zip(*increments), expected):
                    self.assertAlmostEqual(sum(axis)*1000, target, delta=.00001)

    def test_poll_real_position_vectors_emit_measured_counts_and_odometry(self):
        # Raw Emm 0x36 carries sign + unsigned big-endian magnitude.
        # The first values are the four recorded 2026-11-08 static readings.
        counts = (-7, -7, 3, 9)
        commands = []
        for cycle in range(2):
            for i, node in enumerate(NODE_ORDER):
                t = 40*cycle + 10*i
                value = counts[i] + (1, -1, 1, -1)[i]*cycle*100
                raw = bytes([0x36, int(value < 0)]) + abs(value).to_bytes(4, "big") + b"\x6b"
                commands += [f"poll {t}\n", f"reply {t+1} {node<<8:x} 7 {raw.hex(' ')}\n"]
        out = self.replay(*commands, "poll 80\n")
        self.assertEqual([line[-2] for line in out], [f"{n}/366B" for n in (*NODE_ORDER, *NODE_ORDER, 1)])
        raw = b"".join(bytes.fromhex(line[0].split("/")[1]) for line in out if line[0].startswith("REPORT/"))
        first, second = read_reports(io.BytesIO(raw))
        self.assertEqual(first.counts, counts)
        self.assertEqual(first.ages_ms, (39, 29, 19, 9))
        dx, dy, da = body_increment(first, second, second.received_ms)
        self.assertAlmostEqual(dx, .038 * math.tau * 100 / 65536)
        self.assertEqual((dy, da), (0., 0.))
        self.assertEqual(second.fresh_counts(second.received_ms + 75),
                         (None, None, second.counts[2], second.counts[3]))
        self.assertIsNone(body_increment(first, second, second.received_ms + 200))
        bad = raw[:37] + bytes([raw[37] ^ 1])
        self.assertEqual(len(list(read_reports(io.BytesIO(bad + raw[38:])))), 1)

    def test_poll_missing_wrong_late_and_duplicate_can_replies(self):
        out = self.replay("poll 0\n", "reply 2 200 7 36 00 00 00 00 03 6B\n",
                          "reply 3 100 7 36 02 00 00 00 03 6B\n",
                          "reply 11 100 7 36 01 00 00 00 07 6B\n", "poll 11\n",
                          "reply 12 300 7 36 01 ff ff ff ff 6B\n",
                          "reply 13 300 7 36 00 00 00 00 05 6B\n",
                          "failnode 2\n", "poll 21\n", "reply 22 200 7 36 00 00 00 00 03 6B\n",
                          "poll 31\n", "poll 41\n")
        raw = bytes.fromhex(out[-1][0].split("/")[1])
        report, = read_reports(io.BytesIO(raw))
        self.assertEqual(report.counts, (None, -4294967295, None, None))
        self.assertIsNone(body_increment(report, report, report.received_ms))

    def test_can_slot_boundary_for_each_wheel_across_timer_wrap(self):
        for start in (0, 0xfffffff0):
            for delayed in NODE_ORDER:
                with self.subTest(start=start, node=delayed):
                    commands = []
                    for delay in range(11):
                        for i, node in enumerate(NODE_ORDER):
                            t = (start + 40*delay + 10*i) & 0xffffffff
                            reply = (t + (delay if delayed == node else 5)) & 0xffffffff
                            commands += [f'poll {t}\n', f'reply {reply} {node<<8:x} 7 36 00 00 00 00 {node:02x} 6B\n']
                    rows = self.replay(*commands, f'poll {(start+440) & 0xffffffff}\n')
                    data = b''.join(bytes.fromhex(r[0][7:]) for r in rows if r[0].startswith('REPORT/'))
                    reports = list(read_reports(io.BytesIO(data)))
                    self.assertEqual(len(reports), 11)
                    for delay, snapshot in enumerate(reports):
                        valid = tuple(None if node == delayed and delay == 10 else node for node in NODE_ORDER)
                        self.assertEqual(snapshot.counts, valid)
                        target = NODE_ORDER.index(delayed)
                        self.assertEqual(snapshot.ages_ms[target], None if delay == 10 else 40-10*target-delay)

    def test_short_can_reopen_missing_wheel_and_reset_break_odometry(self):
        commands = ["reopen 0\n"]
        for cycle in range(8):
            if cycle == 1:
                commands.append("reopen 40\n")
            for i, node in enumerate(NODE_ORDER):
                t = cycle*40 + i*10
                commands.append(f"poll {t}\n")
                if cycle == 3 and node == 2:
                    continue
                position = "00 00" if node == 4 and cycle >= 6 else "80 00"
                commands.append(f"reply {t+2} {node<<8:x} 7 36 00 00 00 {position} 6B\n")
            if cycle == 0:
                commands.append("poll 40\n")
        out = self.replay(*commands, "poll 320\n")
        raw = b"".join(bytes.fromhex(row[0][7:]) for row in out if row[0].startswith("REPORT/"))
        reports = list(read_reports(io.BytesIO(raw)))
        self.assertEqual([r.sequence for r in reports], [0, 2, 3, 4, 5, 6, 7, 8])
        self.assertEqual(reports[3].counts, (32768, 32768, None, 32768))
        deltas = [body_increment(a, b, b.received_ms) for a, b in zip(reports, reports[1:])]
        zero = (0., 0., 0.)
        self.assertEqual(deltas, [None, zero, None, None, zero, None, zero])

    def test_poll_does_not_publish_expired_positions_as_valid(self):
        out = self.replay("poll 0\n", "reply 1 100 7 36 00 00 00 00 03 6B\n",
                          "poll 10\n", "reply 11 300 7 36 00 00 00 00 04 6B\n",
                          "poll 20\n", "poll 30\n", "poll 111\n")
        report, = read_reports(io.BytesIO(bytes.fromhex(out[-1][0][7:])))
        self.assertEqual(report.counts, (None, 4, None, None))
        self.assertEqual(report.ages_ms, (None, 100, None, None))

    def test_queries_without_replies_cannot_start_motion(self):
        commands = [feed(0, encode(2, 0, 0)), checked_tick(0)]
        for t in range(0, 161, 10):
            if t % 50 == 0:
                commands.append(feed(t, encode_motion(t//50+1, t, 40, 0, 0)))
            commands.extend((f"poll {t}\n", checked_tick(t)))
        out = self.replay(*commands, checked_tick(161))
        self.assertEqual([row for row in out if len(row) == 5], [[*STOPS, "OK"]] * 5)
        reports = [bytes.fromhex(row[0].split("/")[1]) for row in out if row[0].startswith("REPORT/")]
        self.assertEqual(len(reports), 4)
        for report in read_reports(io.BytesIO(b"".join(reports))):
            self.assertEqual(report.counts, (None,) * 4)

    def test_one_missing_wheel_stops_despite_fresh_motion_and_requires_new_stop(self):
        for node in NODE_ORDER:
            with self.subTest(node=node):
                out = self.replay(
                    wheel_round(0), feed(40, encode(2, 0, 40)), checked_tick(40),
                    feed(41, encode_motion(1, 41, 32, 0, 0)), checked_tick(41),
                    wheel_round(40, missing=node), feed(80, encode_motion(2, 80, 32, 0, 0)),
                    checked_tick(80), wheel_round(80), checked_tick(120),
                    feed(121, encode_motion(3, 121, 32, 0, 0)), checked_tick(121),
                    feed(122, encode(2, 4, 122)), checked_tick(122),
                    feed(123, encode_motion(5, 123, 32, 0, 0)), checked_tick(123))
                initial, start, stopped, blocked, reset, resumed = (r for r in out if len(r) == 5)
                self.assertEqual(self.motor_rpm(start), (1, -1, 1, -1))
                self.assertEqual([initial, stopped, blocked, reset], [[*STOPS, "OK"]]*4)
                self.assertEqual(out[-4], ["OK"])  # valid positions alone cannot resume
                self.assertEqual(resumed, start)
                raw = b"".join(bytes.fromhex(r[0][7:]) for r in out if r[0].startswith("REPORT/"))
                before, missing, after = read_reports(io.BytesIO(raw))
                self.assertEqual(missing.counts, tuple(None if n == node else 1 for n in NODE_ORDER))
                self.assertEqual(before.counts, after.counts)

    def test_late_reply_during_next_query_cannot_clear_a_latched_stop(self):
        # CAN 0x36 has no transaction ID. A late reply in the next matching
        # slot can look valid. Do not depend on recognizing it to stay stopped.
        for missing in NODE_ORDER:
            for delay in range(40, 50):
                with self.subTest(missing=missing, delay=delay):
                    following = []
                    for slot, node in enumerate(NODE_ORDER):
                        t = 80 + 10*slot
                        reply = t-40+delay if node == missing else t+5
                        count = 2 if node == missing else 1
                        following.extend((f'poll {t}\n', f'reply {reply} {node<<8:x} 7 36 00 00 00 00 {count:02x} 6B\n'))
                    out = self.replay(
                        wheel_round(0), feed(40, encode(2, 0, 40)), checked_tick(40),
                        feed(41, encode_motion(1, 41, 32, 0, 0)), checked_tick(41),
                        wheel_round(40, missing=missing), checked_tick(80), *following,
                        'poll 120\n', checked_tick(120), feed(121, encode_motion(2, 121, 32, 0, 0)),
                        checked_tick(121), checked_tick(141))
                    initial, start, stop, rejected = (r for r in out if len(r) == 5)
                    self.assertEqual(self.motor_rpm(start), (1, -1, 1, -1))
                    self.assertEqual([initial, stop, rejected], [[*STOPS, 'OK']]*3)
                    self.assertEqual(out[-1], ['OK'])

    def test_wheel_timeout_uses_oldest_completed_sample_across_wrap(self):
        for start in (0, 0xffffffc0):
            with self.subTest(start=start):
                # Oldest reply at +5. A single fresh reply in the next round
                # must not extend the lifetime of the complete round.
                out = self.replay(
                    wheel_round(start), feed(start+40, encode(2, 0, 0)), checked_tick(start+40),
                    feed(start+41, encode_motion(1, 0, 32, 0, 0)), checked_tick(start+41),
                    f"reply {start+45} 100 7 36 00 00 00 00 02 6B\n",
                    checked_tick((start+105) & 0xffffffff), checked_tick((start+106) & 0xffffffff))
                self.assertEqual(self.motor_rpm(out[-3]), (1, -1, 1, -1))
                self.assertEqual(self.motor_rpm(out[-2]), (2, -2, 2, -2))
                self.assertEqual(out[-1], [*STOPS, "OK"])

    def test_can_reopen_invalidates_readiness_and_early_stop_cannot_arm(self):
        out = self.replay(
            wheel_round(0), feed(40, encode(2, 0, 40)), checked_tick(40),
            feed(41, encode_motion(1, 41, 32, 0, 0)), checked_tick(41),
            "reopen 42\n", checked_tick(42), feed(43, encode(2, 2, 43)), checked_tick(43),
            wheel_round(44), feed(85, encode_motion(3, 85, 32, 0, 0)), checked_tick(85),
            feed(86, encode(2, 4, 86)), checked_tick(86),
            feed(87, encode_motion(5, 87, 32, 0, 0)), checked_tick(87))
        initial, start, stopped, early, blocked, reset, resumed = (r for r in out if len(r) == 5)
        self.assertEqual(self.motor_rpm(start), (1, -1, 1, -1))
        self.assertEqual([initial, stopped, early, blocked, reset], [[*STOPS, "OK"]]*5)
        self.assertEqual(resumed, start)

    def test_valid_feedback_does_not_refresh_motion_watchdog(self):
        uart = self.pi_uart(600)
        with uart.session() as link:
            link.drive_for((32, 0, 0), 300)
        # Disconnect only Pi TX after the second motion frame; wheel replies
        # and F405 TX continue. Last motion at 330 ms, expiry at 491 ms.
        self.assertEqual([(t, data[2]) for t, data in uart.writes[:4]],
                         [(200, 2), (280, 2), (280, 1), (330, 1)])
        outputs, reports = self.run_commands(uart.writes[:4], 600, dynamic=False)
        self.assertEqual([t for t, _ in outputs], [200, 280, *range(280, 491, 20), 491])
        self.assertEqual(self.motor_rpm(outputs[-2][1]), (8, -8, 8, -8))
        self.assertEqual(outputs[-1][1], [*STOPS, 'OK'])
        self.assertEqual([r.time_ms for r in reports], list(range(200, 601, 40)))
        for report in reports:
            self.assertEqual(report.counts, (1, 1, 1, 1))
