"""Passive F405 RX diagnostics. Live observations and CSV playback share one gate."""
import csv
from datetime import datetime, timedelta, timezone
import time

from .bridge_wire import MAGIC, decode_stream
from .drive import POLL_US, STARTUP_US, ResetFragment, WheelGuard, read_available
from .wheel_feedback import MAX_AGE_MS, NODES, decode_report


FIELDS = ('timestamp', 'hex', 'elapsed_us', 'index', 'event')
MAX_CHUNK = 4096


def check_span_limit(counts):
    if counts is not None and (type(counts) is not int or counts < 0):
        raise ValueError('max-span-counts must be a nonnegative integer')


def _intervals(values):
    if not values:
        return None
    ordered = sorted(values)
    return {'min': ordered[0], 'p95': ordered[(95 * len(ordered) - 1) // 100], 'max': ordered[-1]}


class LinkCheck:
    """Keep counting wire faults after the first point where drive would abort."""

    def __init__(self, max_span_counts=None):
        check_span_limit(max_span_counts)
        self.max_span_counts = max_span_counts
        self.span_fault = None
        self.guard = WheelGuard(0)
        self.reset = ResetFragment(0)
        self.first_fault = self.ready_us = None
        self.pending = b''
        self.last = None
        self.first_rx_us = None
        self.last_rx_us = None
        self.elapsed_us = self.max_poll_us = self.total_bytes = 0
        self.reports = self.complete = self.rejected = self.malformed = 0
        self.gaps = self.duplicates = self.restarts = 0
        self.stm_intervals = []
        self.rx_intervals = []
        self.nodes = [{'node': node, 'missing': 0, 'expired': 0, 'max_age_ms': None,
                       'min_count': None, 'max_count': None, 'span_counts': None} for node in NODES]

    def poll(self, elapsed_us, chunk):
        if elapsed_us < self.elapsed_us or len(chunk) > MAX_CHUNK:
            raise ValueError('invalid RX timestamp or chunk size')
        self.max_poll_us = max(self.max_poll_us, elapsed_us - self.elapsed_us)
        self.elapsed_us = elapsed_us
        self.total_bytes += len(chunk)
        now_ms = elapsed_us // 1000
        if self.first_fault is None:
            try:
                if not self.guard.ready and elapsed_us >= STARTUP_US:
                    raise TimeoutError('no continuous F405 wheel feedback before start')
                self.guard.observe(now_ms, chunk)
                if self.guard.ready and self.ready_us is None:
                    self.ready_us = elapsed_us
            except (ValueError, OSError) as exc:
                self.first_fault = {'at_us': elapsed_us, 'reason': str(exc)}
                last = self.guard.last
                if last is not None:
                    self.first_fault.update(
                        last_good_sequence=last.sequence,
                        since_good_rx_ms=now_ms - self.guard.last_complete_ms,
                        last_guard_age_ms=max(last.ages_ms) + now_ms - last.received_ms,
                    )
        chunk = self.reset.feed(now_ms, chunk)
        if not chunk:
            return
        frames, self.pending, rejected = decode_stream(self.pending + chunk)
        self.rejected += rejected
        if not self.pending.startswith(bytes([MAGIC])):
            self.pending = b''
        for frame in frames:
            try:
                report = decode_report(frame, now_ms)
            except ValueError:
                self.malformed += 1
                continue
            self._report(report)

    def _report(self, report):
        self.reports += 1
        if self.first_rx_us is None:
            self.first_rx_us = self.elapsed_us
        self.last_rx_us = self.elapsed_us
        if None not in report.fresh_counts(report.received_ms):
            self.complete += 1
        for stats, count, age in zip(self.nodes, report.counts, report.ages_ms):
            if count is None:
                stats['missing'] += 1
                continue
            stats['expired'] += age > MAX_AGE_MS
            stats['max_age_ms'] = max(age, stats['max_age_ms'] or 0)
            for key, compare in (('min_count', min), ('max_count', max)):
                stats[key] = count if stats[key] is None else compare(stats[key], count)
            stats['span_counts'] = stats['max_count'] - stats['min_count']
            if (self.max_span_counts is not None and self.span_fault is None
                    and stats['span_counts'] > self.max_span_counts):
                self.span_fault = {'node': stats['node'], 'at_us': self.elapsed_us,
                                   'sequence': report.sequence, 'span_counts': stats['span_counts']}
        if self.last is not None:
            self.rx_intervals.append(report.received_ms - self.last.received_ms)
            dt = (report.time_ms - self.last.time_ms) & 0xffffffff
            delta = (report.sequence - self.last.sequence) & 0xffffffff
            if delta == 0:
                self.duplicates += 1
            elif delta >= 0x80000000 or not 0 < dt < 0x80000000:
                self.restarts += 1
            else:
                self.gaps += delta - 1
                self.stm_intervals.append(dt)
        self.last = report

    def result(self):
        fault = self.first_fault
        if fault is None and (not self.guard.ready or self.pending):
            fault = {'at_us': self.elapsed_us, 'reason': 'incomplete F405 observation'}
        # Compare *durations* only. This includes changes in queuing and poll
        # phase; it is not a measurement of one-way delay or oscillator error.
        span_difference_us = None
        if self.stm_intervals and not (self.restarts or self.duplicates or self.gaps):
            span_difference_us = self.last_rx_us - self.first_rx_us - 1000 * sum(self.stm_intervals)
        return {
            'ok': fault is None and self.span_fault is None, 'scope': 'F405_RX_only',
            'rx_ok': fault is None, 'first_fault': fault,
            'max_span_counts': self.max_span_counts, 'span_fault': self.span_fault,
            'elapsed_us': self.elapsed_us, 'ready_us': self.ready_us,
            'max_poll_us': self.max_poll_us, 'bytes': self.total_bytes,
            'reset_fragment_bytes': self.reset.discarded,
            'reports': self.reports, 'complete_reports': self.complete,
            'sequence_gaps': self.gaps, 'duplicates': self.duplicates,
            'backwards_or_reset': self.restarts, 'rejected_candidates': self.rejected,
            'invalid_reports': self.malformed, 'trailing_bytes': len(self.pending),
            'rx_minus_stm_span_us': span_difference_us,
            'stm_intervals_ms': _intervals(self.stm_intervals),
            'rx_intervals_ms': _intervals(self.rx_intervals), 'nodes': self.nodes,
        }

    def finished(self, duration_ms):
        # A final fragment gets one extra slot, not another full observation.
        return self.elapsed_us >= duration_ms * 1000 + (10_000 if self.pending else 0)


def check_duration(duration_ms):
    if type(duration_ms) is not int or not 200 <= duration_ms <= 3_600_000:
        raise ValueError('observation duration must be 200..3600000 ms')


def observe(stream, duration_ms, record=None, *, max_span_counts=None,
            clock=time.perf_counter_ns, sleep=time.sleep):
    """Read only. Record empty polls too: elapsed silence is part of the evidence."""
    check_duration(duration_ms)
    if stream.timeout != 0:
        raise ValueError('link check requires a nonblocking UART')
    check = LinkCheck(max_span_counts)
    writer = csv.writer(record) if record is not None else None
    stream.reset_input_buffer()
    # Use DriveLink's clock family: on Windows Python 3.12 monotonic_ns()
    # advanced in 15/16 ms steps, coarser than the 5 ms polling period.
    epoch = datetime.now(timezone.utc)
    start = clock()
    if writer:
        writer.writerow(FIELDS)
        policy = '' if max_span_counts is None else f':max-span-counts:{max_span_counts}'
        writer.writerow((epoch.isoformat(), '', 0, 0, f'begin:{duration_ms}{policy}'))
    index = 0
    while True:
        chunk = read_available(stream, MAX_CHUNK)
        elapsed = (clock() - start) // 1000
        check.poll(elapsed, chunk)
        index += 1
        finished = check.finished(duration_ms)
        if writer:
            wall = epoch + timedelta(microseconds=elapsed)
            writer.writerow((wall.isoformat(), chunk.hex(), elapsed, index, 'end' if finished else 'poll'))
        if finished:
            return check.result()
        sleep(POLL_US / 1_000_000)


def replay(source, *, max_span_counts=None):
    """Reject partial sessions, reordered rows and legacy files without a clock."""
    check_span_limit(max_span_counts)
    rows = csv.reader(source, strict=True)
    ended = False
    try:
        if next(rows, None) != list(FIELDS):
            raise ValueError('expected check-link CSV header')
        for i, row in enumerate(rows):
            if ended or len(row) != len(FIELDS):
                raise ValueError('unexpected check-link CSV row')
            stamp, raw, elapsed, index, event = row
            if int(index) != i or len(raw) > MAX_CHUNK * 2:
                raise ValueError('invalid check-link index or chunk size')
            wall = datetime.fromisoformat(stamp)
            us = int(elapsed)
            if i == 0:
                if us or raw or not event.startswith('begin:') or wall.tzinfo is None:
                    raise ValueError('invalid check-link session start')
                duration, has_limit, limit = event[6:].partition(':max-span-counts:')
                duration_ms = int(duration)
                check_duration(duration_ms)
                if has_limit:
                    stored_limit = int(limit)
                    if max_span_counts is not None and max_span_counts != stored_limit:
                        raise ValueError('max-span-counts conflicts with recorded limit')
                    max_span_counts = stored_limit
                check = LinkCheck(max_span_counts)
                epoch = wall
                continue
            if event not in ('poll', 'end') or wall - epoch != timedelta(microseconds=us):
                raise ValueError('invalid check-link event or clock')
            chunk = bytes.fromhex(raw)
            if chunk.hex() != raw:
                raise ValueError('expected contiguous lowercase hex bytes')
            check.poll(us, chunk)
            ended = event == 'end'
            if ended != check.finished(duration_ms):
                raise ValueError('check-link end event inconsistent with observation duration')
    except (csv.Error, OverflowError, TypeError, ValueError) as exc:
        raise ValueError(f'check-link CSV line {rows.line_num}: {exc}') from exc
    if not ended:
        raise ValueError('incomplete check-link CSV: missing end row')
    return check.result()
