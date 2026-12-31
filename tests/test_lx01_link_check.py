"""The stationary link inspection must not write commands or lose evidence."""
import csv
import io
import json
from pathlib import Path
import sys
import tempfile
import time
import unittest
from unittest.mock import MagicMock, patch

from raspberry_pi.__main__ import main
from raspberry_pi.bridge_wire import encode
from raspberry_pi.drive import DriveLink, REPORT_BYTES
from raspberry_pi.link_check import LinkCheck, observe, replay
from simulation.webots.mecanum.bridge_wire_capture import convert_csv
from tests.test_lx01_stm_chassis import VirtualUart, report


class PacedFeedback:
    """Read-only emulated 115200 8N1 line, one C wheel report per 40 ms."""
    timeout = 0

    def __init__(self, data, clock=time.perf_counter_ns):
        if len(data) % REPORT_BYTES:
            raise ValueError('partial wheel report')
        self.data = data
        self.clock = clock

    def reset_input_buffer(self):
        self.started = self.clock()
        self.offset = 0

    @property
    def in_waiting(self):
        completed, phase_ns = divmod(self.clock() - self.started, 40_000_000)
        if not completed:
            return 0
        partial = min(REPORT_BYTES, phase_ns * 115200 // 10_000_000_000)
        arrived = min(len(self.data), (completed-1)*REPORT_BYTES + partial)
        return arrived - self.offset

    def read(self, size):
        if not 0 < size <= self.in_waiting:
            raise AssertionError('read exceeded available bytes')
        self.offset += size
        return self.data[self.offset-size:self.offset]


class PhasedUart(PacedFeedback):
    """Memory-only sink, resetting RX at a known phase of the first C report."""

    def __init__(self, data, phase_ns, clock=time.perf_counter_ns):
        super().__init__(data, clock)
        self.phase_ns = phase_ns
        self.writes = []

    def reset_input_buffer(self):
        super().reset_input_buffer()
        self.started -= 40_000_000 + self.phase_ns
        self.offset = min(REPORT_BYTES, self.phase_ns * 115200 // 10_000_000_000)

    def write(self, data):
        self.writes.append((self.clock(), data))
        return len(data)


PHASES_NS = tuple(i*1_000_000 for i in range(40)) + tuple(
    i * 10_000_000_000 // 115200 + 1 for i in range(1, REPORT_BYTES))


class PassiveUart(VirtualUart):
    def write(self, data):
        raise AssertionError('diagnostic attempted to transmit')

    def capture(self, duration=400, **options):
        record = io.StringIO()
        result = observe(self, duration, record, clock=lambda: round(self.time * 1e9),
                         sleep=self.sleep, **options)
        record.seek(0)
        return result, record


def healthy(start=40, count=10):
    return [(start + 40*i, report(i, 40*i)) for i in range(count)]


class LinkCheckTests(unittest.TestCase):
    def test_drive_at_each_reset_phase_and_byte_boundary(self):
        data = b''.join(report(i, 40*i, position=165) for i in range(30))
        for phase in PHASES_NS:
            with self.subTest(phase=phase):
                clock = VirtualUart()
                stream = PhasedUart(data, phase, lambda: round(clock.time * 1e9))
                with DriveLink(stream, clock=lambda: clock.time, sleep=clock.sleep) as link:
                    self.assertEqual(link.drive_for((32, 0, 0), 1000), 20)
                self.assertEqual([frame[2] for _, frame in stream.writes], [2, 2, *([1]*20), 2])
                self.assertEqual(stream.writes[-1][0] - stream.writes[2][0], 1_000_000_000)

    def test_line_emulator_accounts_for_stop_bits_and_queued_bytes(self):
        clock_ns = 0
        wire = b''.join(frame for _, frame in healthy(count=3))
        stream = PacedFeedback(wire, lambda: clock_ns)
        stream.reset_input_buffer()
        for clock_ns, expected in ((40_000_000, 0), (40_086_805, 0), (40_086_806, 1),
                                   (43_298_611, 37), (43_298_612, 38)):
            self.assertEqual(stream.in_waiting, expected)
        self.assertEqual(stream.read(7), wire[:7])
        clock_ns = 84_000_000
        self.assertEqual(stream.in_waiting, 69)
        self.assertEqual(stream.read(69), wire[7:76])
        clock_ns = 11_000_000_000
        self.assertEqual(stream.in_waiting, 38)

    def test_paced_feedback_live_and_replay_results_match(self):
        clock = PassiveUart()
        def now():
            return round(clock.time * 1e9)

        stream = PacedFeedback(b''.join(frame for _, frame in healthy(count=25)), now)
        output = io.StringIO()
        result = observe(stream, 1010, output, clock=now, sleep=clock.sleep)
        output.seek(0)
        self.assertEqual(result, replay(output))
        self.assertTrue(result['ok'])
        self.assertEqual(result['reports'], 25)
        self.assertEqual(result['ready_us'], 85_000)

    def test_one_reset_suffix_with_embedded_sync_bytes_is_not_a_bad_report(self):
        # A5 is both the sync byte and an ordinary position/CRC/sequence byte.
        first = report(165, 6600, position=165)
        following = [(40*i, report(165+i, 6600+40*i, position=165)) for i in range(1, 6)]
        for cut in range(1, REPORT_BYTES):
            with self.subTest(cut=cut):
                result, trace = PassiveUart([(5, first[cut:])] + following).capture(200)
                self.assertTrue(result['ok'])
                self.assertEqual(result['reset_fragment_bytes'], REPORT_BYTES-cut)
                self.assertEqual(result['ready_us'], 80000)
                self.assertEqual(result['reports'], 5)
                self.assertEqual(result['rejected_candidates'], 0)
                self.assertEqual(result, replay(trace))

    def test_initial_sync_never_discards_a_complete_damaged_frame_or_second_burst(self):
        first = report(0, 0)
        corrupt = first[:-1] + bytes([first[-1] ^ 1])
        for bursts in ([(5, corrupt)], [(1, corrupt[:8]), (5, corrupt[8:])],
                       [(5, first[6:]), (25, b'\x42')], [(15, b'\x42')]):
            result, trace = PassiveUart(bursts + healthy()).capture()
            self.assertFalse(result['ok'])
            self.assertIsNone(result['ready_us'])
            self.assertEqual(result, replay(trace))

    def test_early_split_first_report_keeps_the_original_age_bound(self):
        first = report(0, 0)
        check = LinkCheck()
        check.poll(1000, first[:3])
        check.poll(6000, first[3:])
        self.assertEqual(check.guard.last.received_ms, 0)
        self.assertEqual(check.result()['reset_fragment_bytes'], 0)
        check.poll(66000, b'')
        self.assertIn('stale', check.result()['first_fault']['reason'])

    def test_passive_check_preserves_chunks_and_all_poll_times(self):
        chunks = [(0, b'stale before reset')]
        for when, frame in healthy(start=35):
            chunks.extend(((when, frame[:12]), (when+5, frame[12:])))
        result, data = PassiveUart(chunks).capture()
        self.assertEqual(result, replay(data))
        self.assertTrue(result['ok'])
        self.assertEqual(result['ready_us'], 80_000)
        self.assertEqual(result['reports'], 10)
        self.assertEqual(result['complete_reports'], 10)
        self.assertEqual(result['bytes'], 380)
        self.assertEqual(result['max_poll_us'], 5000)
        self.assertEqual(result['rx_minus_stm_span_us'], 0)
        self.assertEqual(result['rx_intervals_ms'], {'min': 40, 'p95': 40, 'max': 40})
        self.assertEqual(result['stm_intervals_ms'], result['rx_intervals_ms'])
        self.assertEqual([n['node'] for n in result['nodes']], [1, 3, 2, 4])
        self.assertEqual([n['max_age_ms'] for n in result['nodes']], [35, 25, 15, 5])
        with tempfile.TemporaryDirectory() as directory:
            capture = Path(directory) / 'check.csv'
            capture.write_text(data.getvalue(), encoding='utf-8', newline='')
            legacy = convert_csv(capture, Path(directory) / 'out.jsonl')
            self.assertEqual(legacy, {'frames': 10, 'rejected_frames': 0, 'trailing_bytes': 0})

    def test_no_reports_or_silent_tail_does_not_pass(self):
        for events, first_fault in (([], 200_000), (healthy(count=4), 225_000)):
            with self.subTest(first_fault=first_fault):
                result, record = PassiveUart(events).capture()
                self.assertFalse(result['ok'])
                self.assertEqual(result['first_fault']['at_us'], first_fault)
                self.assertEqual(replay(record), result)

    def test_excursion_and_return_to_origin_are_not_a_stationary_pass(self):
        events = healthy()
        # Only the second slot (node 3) moves: +1 to -9, then back to +1.
        payload = bytearray(events[3][1][12:-4])
        payload[1] = 2
        payload[8] = 9
        events[3] = (160, encode(16, 3, 120, bytes(payload)))
        result, record = PassiveUart(events).capture(max_span_counts=9)
        self.assertTrue(result['rx_ok'])
        self.assertFalse(result['ok'])
        self.assertIsNone(result['first_fault'])
        self.assertEqual(result['span_fault'], {'node': 3, 'at_us': 160000, 'sequence': 3, 'span_counts': 10})
        self.assertEqual([n['span_counts'] for n in result['nodes']], [0, 10, 0, 0])
        self.assertEqual(replay(record), result)
        record.seek(0)
        with self.assertRaisesRegex(ValueError, 'conflicts'):
            replay(record, max_span_counts=10)
        unconstrained, raw = PassiveUart(events).capture()
        self.assertIsNone(unconstrained['max_span_counts'])
        self.assertTrue(unconstrained['ok'])
        self.assertTrue(replay(raw, max_span_counts=10)['ok'])
        raw.seek(0)
        self.assertEqual(replay(raw, max_span_counts=9), result)

    def test_zero_span_is_explicit_and_invalid_limits_fail_before_device_open(self):
        result, record = PassiveUart(healthy()).capture(max_span_counts=0)
        self.assertTrue(result['ok'])
        self.assertEqual(result, replay(record))
        for limit in (-1, True, 1.0):
            with self.assertRaises(ValueError):
                LinkCheck(limit)
        with patch.dict(sys.modules, serial=MagicMock()) as modules, \
             patch('sys.stderr', new_callable=io.StringIO):
            self.assertEqual(main(['check-link', '--uart', 'mock', '--max-span-counts', '-1']), 2)
            modules['serial'].Serial.assert_not_called()

    def test_recovery_does_not_erase_missing_nodes_and_other_faults(self):
        events = healthy(count=2)
        events += [(120, report(2, 80, valid=13)), (160, report(3, 120, oldest=101)),
                   (200, report(5, 160)), (240, report(5, 160)), (280, report(0, 10)),
                   (320, report(1, 50, position=2)), (360, report(2, 90, position=3))]
        result, record = PassiveUart(events).capture()
        self.assertFalse(result['ok'])
        self.assertEqual(result['first_fault']['at_us'], 120_000)
        self.assertEqual([n['missing'] for n in result['nodes']], [0, 1, 0, 0])
        self.assertEqual([n['expired'] for n in result['nodes']], [1, 0, 0, 0])
        self.assertEqual(result['nodes'][0]['max_count'], 3)
        self.assertEqual(result['sequence_gaps'], 1)
        self.assertEqual(result['duplicates'], 1)
        self.assertEqual(result['backwards_or_reset'], 1)
        self.assertIsNone(result['rx_minus_stm_span_us'])
        self.assertEqual(result['complete_reports'], 7)
        self.assertEqual(result, replay(record))

    def test_bad_crc_wrong_type_partial_and_backlog_are_not_clean(self):
        corrupt = bytearray(report(2, 80))
        corrupt[-1] ^= 1
        for data, field in ((bytes(corrupt), 'rejected_candidates'), (encode(2, 2, 80), 'invalid_reports'),
                            (report(2, 80)[:7], 'trailing_bytes'),
                            (report(2, 80)+report(3, 120), 'reports')):
            with self.subTest(field=field):
                result, record = PassiveUart(healthy(count=2) + [(120, data)]).capture()
                self.assertFalse(result['ok'])
                self.assertGreater(result[field], 0)
                self.assertEqual(result, replay(record))

    def test_end_at_fragment_boundary_allows_one_more_slot(self):
        wire = report(9, 360)
        events = healthy(count=9) + [(400, wire[:5]), (405, wire[5:])]
        result, record = PassiveUart(events).capture()
        self.assertTrue(result['ok'])
        self.assertEqual(result['elapsed_us'], 405000)
        self.assertEqual(result, replay(record))
        lines = record.getvalue().splitlines(keepends=True)
        lines[-2] = lines[-2].replace('poll', 'end')
        with self.assertRaisesRegex(ValueError, 'end event'):
            replay(io.StringIO(''.join(lines[:-1])))
        failed, _ = PassiveUart(events[:-1]).capture()
        self.assertEqual(failed['elapsed_us'], 410000)
        self.assertFalse(failed['ok'])

    def test_wrap_is_not_a_reset_and_clock_mismatch_is_reported(self):
        first = report(0xffffffff, 0xfffffff0)
        second = report(0, 24)
        check = LinkCheck()
        for n in range(0, 81, 5):
            check.poll(n*1000, {40: first, 80: second}.get(n, b''))
        self.assertTrue(check.result()['ok'])
        self.assertEqual(check.result()['backwards_or_reset'], 0)
        self.assertEqual(check.result()['sequence_gaps'], 0)
        check.poll(90_000, report(1, 64))
        result = check.result()
        self.assertFalse(result['ok'])
        self.assertEqual(result['rx_intervals_ms']['min'], 10)
        self.assertEqual(result['stm_intervals_ms']['min'], 40)
        self.assertEqual(result['rx_minus_stm_span_us'], -30000)

    def test_growing_delay_is_visible_and_cannot_extend_age_limit(self):
        # Every report is present. An extra 1 ms per round could be queueing
        # or clock skew; the RX-only diagnostic must not silently correct it.
        check = LinkCheck()
        for ms in range(1, 1690):
            n, offset = divmod(ms, 41)
            check.poll(ms*1000, report(n, n*40) if not offset else b'')
        result = check.result()
        self.assertFalse(result['ok'])
        self.assertEqual(result['complete_reports'], 41)
        self.assertEqual(result['sequence_gaps'], 0)
        self.assertEqual(result['rx_minus_stm_span_us'], 40000)
        self.assertEqual(result['first_fault']['last_guard_age_ms'], 101)
        self.assertLessEqual(result['first_fault']['since_good_rx_ms'], 41)

    def test_malformed_truncated_or_edited_session_is_not_replayable(self):
        _, record = PassiveUart(healthy()).capture()
        lines = record.getvalue().splitlines(keepends=True)
        rows = list(csv.reader(lines))
        rows[3][2] = str(int(rows[3][2]) + 1)
        changed = io.StringIO()
        csv.writer(changed).writerows(rows)
        for bad in (lines[:-1], lines[:4]+lines[5:], lines+[lines[-1]], lines[1:],
                    [lines[0], lines[1].replace('begin:400', 'begin:900')]+lines[2:],
                    [lines[0], lines[1].replace('begin:400', 'begin:200')]+lines[2:],
                    [''.join(lines).replace('a50110', 'a5 0110', 1)],
                    [lines[0], lines[1].replace('begin:400', 'begin:400:max-span-counts:')]+lines[2:],
                    [changed.getvalue()],
                    ['timestamp,hex\n'], ['not a trace\n']):
            with self.subTest(prefix=str(bad)[:180]), self.assertRaises(ValueError):
                replay(io.StringIO(''.join(bad)))

    def test_short_read_leaves_an_incomplete_record(self):
        class ShortRead(PassiveUart):
            def read(self, size):
                return super().read(size)[:-1]

        uart = ShortRead(healthy())
        record = io.StringIO()
        with self.assertRaisesRegex(OSError, 'short'):
            observe(uart, 400, record, clock=lambda: round(uart.time * 1e9), sleep=uart.sleep)
        record.seek(0)
        with self.assertRaisesRegex(ValueError, 'missing end'):
            replay(record)

    def test_delayed_start_and_quiet_tail_are_distinct_failures(self):
        result, record = PassiveUart(healthy(start=160)).capture()
        self.assertFalse(result['ok'])
        self.assertIsNone(result['ready_us'])
        self.assertEqual(result['first_fault']['at_us'], 200000)
        self.assertEqual(result['reports'], 7)
        self.assertEqual(result, replay(record))

    def test_uart_cli_record_and_replay_no_serial_import_on_replay(self):
        serial = MagicMock()
        uart = PassiveUart(healthy())
        serial.Serial.return_value.__enter__.return_value = uart
        with tempfile.TemporaryDirectory() as directory:
            dest = Path(directory) / 'test.csv'
            live = ['check-link', '--uart', 'mock', '--duration-ms', '400', '--record', str(dest)]
            offline = ['check-link', '--replay', str(dest)]
            with patch.dict(sys.modules, serial=serial), patch('sys.stdout', new_callable=io.StringIO) as out, \
                 patch('raspberry_pi.link_check.observe', side_effect=lambda s, d, r, **opts: observe(
                     s, d, r, clock=lambda: round(s.time * 1e9), sleep=s.sleep, **opts)):
                self.assertEqual(main(live), 0)
                first = json.loads(out.getvalue())
                before = dest.read_bytes()
                with patch('sys.stderr', new_callable=io.StringIO):
                    self.assertEqual(main(live), 2)
                self.assertEqual(dest.read_bytes(), before)
            serial.Serial.assert_called_once_with('mock', 115200, timeout=0, exclusive=True)
            with patch.dict(sys.modules, serial=None), patch('sys.stdout', new_callable=io.StringIO) as out:
                self.assertEqual(main(offline), 0)
                self.assertEqual(first, json.loads(out.getvalue()))
                with patch('sys.stderr', new_callable=io.StringIO):
                    self.assertEqual(main(offline + ['--duration-ms', '400']), 2)
                _, empty = PassiveUart().capture()
                dest.write_text(empty.getvalue(), encoding='utf-8', newline='')
                self.assertEqual(main(offline), 1)

    def test_invalid_duration_or_blocking_stream_never_enters_observation(self):
        stream = PassiveUart()
        for duration in (0, 199, 3600001, 200.0, True):
            with self.assertRaises(ValueError):
                observe(stream, duration)
        stream.timeout = 0.2
        with self.assertRaises(ValueError):
            observe(stream, 200)
