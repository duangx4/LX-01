"""Bounded timed and feedback-controlled motion on the F405 binary link."""
import io
import os
import stat
import time

from .bridge_wire import CRC, HEADER, MAGIC, VERSION, WHEEL_REPORT, decode_stream, encode, encode_motion
from .wheel_feedback import REPORT_PAYLOAD_BYTES, body_increment, decode_report


WATCHDOG_US = 160_000
REFRESH_US = 50_000
POLL_US = 5_000
STARTUP_US = 200_000
REPORT_BYTES = HEADER.size + REPORT_PAYLOAD_BYTES + CRC.size
REPORT_PREFIX = bytes((MAGIC, VERSION, WHEEL_REPORT))
MIN_ROUND_MS = 4 * 10  # four F405 query slots
SETTLE_INTERVALS = 4
SETTLE_US = 600_000
NO_PROGRESS_US = 240_000


class ResetFragment:
    """Identify at most one short burst left by resetting RX mid-report."""

    GAP_MS = 2 * POLL_US // 1000  # 38 bytes need 3.30 ms, reports are >=40 ms apart

    def __init__(self, now_ms):
        self.until_ms = now_ms + self.GAP_MS
        self.held = b''
        self.discarded = 0

    def feed(self, now_ms, chunk):
        if self.until_ms is None:
            return chunk
        if now_ms >= self.until_ms:
            self.discarded = len(self.held)
            self.held = b''
            self.until_ms = None
            return chunk
        if not chunk:
            return b''
        self.held += chunk
        if len(self.held) < REPORT_BYTES:
            self.until_ms = now_ms + self.GAP_MS
            return b''
        result, self.held = self.held, b''
        self.until_ms = None
        return result


class WheelGuard:
    """One stream of timestamped RX chunks. No UART writes or clock access."""

    _increment = staticmethod(body_increment)

    def __init__(self, now_ms, on_increment=None):
        self.reset = ResetFragment(now_ms)
        self.on_increment = on_increment
        self.pending = b''
        self.last_poll_ms = now_ms
        self.started_ms = now_ms
        self.last_complete_ms = None
        self.last = None
        self.ready = False

    def check_age(self, now_ms):
        if self.last is not None and None in self.last.fresh_counts(now_ms):
            raise TimeoutError('stale F405 wheel feedback')

    def observe(self, now_ms, chunk):
        if now_ms < self.last_poll_ms:
            raise OSError('non-monotonic wheel feedback clock')
        self.check_age(now_ms)
        # A byte could have arrived just after the preceding poll. Keep that
        # bound across fragments instead of dating the frame by its last byte.
        held = self.reset.held
        chunk = self.reset.feed(now_ms, chunk)
        if not self.pending and (not held or self.reset.discarded):
            self.started_ms = self.last_poll_ms
        self.last_poll_ms = now_ms
        if not chunk:
            return
        if len(chunk) > REPORT_BYTES:
            raise OSError('F405 wheel feedback backlog')
        data = self.pending + chunk
        frames, self.pending, bad = decode_stream(data)
        if bad or len(frames) > 1:
            raise OSError('corrupt or batched F405 wheel feedback')
        # Outside the reset window, discarded noise is a fault too.
        if not self.pending.startswith(bytes([MAGIC])):
            self.pending = b''
        # The generic codec may be waiting for a longer payload. A wheel
        # report has a fixed schema, so don't refresh motion during that wait.
        if self.pending:
            if frames:
                raise OSError('F405 wheel feedback backlog')
            if (not REPORT_PREFIX.startswith(self.pending[:len(REPORT_PREFIX)]) or
                    len(self.pending) >= HEADER.size and self.pending[HEADER.size-1] != REPORT_PAYLOAD_BYTES):
                raise OSError('invalid F405 wheel feedback header')
        if len(data) != len(frames) * REPORT_BYTES + len(self.pending):
            raise OSError('unexpected bytes in F405 wheel feedback')
        if not frames:
            return
        frame = frames[0]
        received_ms = self.started_ms
        if self.last is not None:
            # The clocks have different epochs. Bound delivery lag by elapsed
            # STM time, with uint32 wrap, never by comparing absolute clocks.
            dt = (frame['time_ms'] - self.last.time_ms) & 0xffffffff
            # A backlog can also be delivered one frame per read. Allow two
            # poll periods of timing jitter, but never a compressed burst.
            if dt < MIN_ROUND_MS or now_ms - self.last_complete_ms + 2 * POLL_US // 1000 < dt:
                raise OSError('invalid F405 wheel feedback cadence')
            received_ms = min(received_ms, self.last.received_ms + dt)
        report = decode_report(frame, received_ms)
        if None in report.fresh_counts(now_ms):
            raise OSError('incomplete or expired F405 wheel feedback')
        if self.last is not None:
            delta = self._increment(self.last, report, now_ms)
            if delta is None:
                raise OSError('discontinuous F405 wheel feedback')
            if self.on_increment is not None:
                self.on_increment(delta)
            self.ready = True
        self.last = report
        self.last_complete_ms = now_ms


def read_available(stream, limit):
    """Bound a single nonblocking read, including when the UART is flooded."""
    waiting = stream.in_waiting
    if not waiting:
        return b''
    size = min(waiting, limit)
    chunk = stream.read(size)
    if len(chunk) != size:
        raise OSError('short F405 UART read')
    return chunk


class DriveLink:
    """One bounded move per session. Only timed captures omit feedback."""

    _guard_type = WheelGuard

    def __init__(self, stream, *, capture=False, clock=time.perf_counter, sleep=time.sleep):
        if capture and not isinstance(stream, io.BytesIO):
            if not hasattr(stream, 'fileno') or not stat.S_ISREG(os.fstat(stream.fileno()).st_mode):
                raise ValueError('offline capture requires a regular file or BytesIO')
        self.stream = stream
        self.capture = capture
        self.clock = clock
        self.sleep = sleep
        self.sequence = 0
        self.stopped = False
        self.available = False

    def _send(self, data):
        if self.stream.write(data) != len(data):
            raise OSError("short F405 frame write")
        self.sequence = (self.sequence + 1) & 0xFFFFFFFF

    def _now_us(self):
        return round(self.clock() * 1_000_000)

    def stop(self):
        self._send(encode(2, self.sequence, (self._now_us() // 1000) & 0xFFFFFFFF))
        self.stopped = True

    def __enter__(self):
        # The F405 accepts a new STOP/sequence epoch after 160 ms of silence.
        self.sleep(0.200)
        self.sequence = 0
        self.stop()
        self.available = True
        return self

    def __exit__(self, exc_type, exc, tb):
        self.available = False
        if not self.stopped:
            self.stop()

    def _wait_for_wheels(self, on_increment):
        if getattr(self.stream, 'timeout', 0) != 0 or not hasattr(self.stream, 'reset_input_buffer'):
            raise OSError('drive requires a nonblocking bidirectional UART')
        self.stream.reset_input_buffer()
        start = self._now_us()
        guard = self._guard_type(start // 1000, on_increment)
        while True:
            chunk = read_available(self.stream, REPORT_BYTES + 1)
            now = self._now_us()
            if now - start >= STARTUP_US:
                raise TimeoutError('no continuous F405 wheel feedback before start')
            guard.observe(now // 1000, chunk)
            if guard.ready:
                # The initial STOP may have preceded F405 wheel readiness.
                self.stop()
                return guard
            self.sleep(POLL_US / 1_000_000)

    def drive_for(self, velocity, duration_ms):
        """Refresh until the deadline. An interrupted control loop ends the command."""
        return self._drive(lambda: velocity, duration_ms, None)

    def drive_until(self, command, timeout_ms, *, on_increment):
        """Refresh from odometry until command() requests STOP by returning None."""
        if self.capture or on_increment is None:
            raise ValueError('tracking requires wheel feedback')
        return self._drive(command, timeout_ms, on_increment)

    def _confirm_stop(self, guard):
        stopped_at = self._now_us()
        previous = None
        stable = 0
        while stable < SETTLE_INTERVALS:
            self.sleep(POLL_US / 1_000_000)
            chunk = read_available(self.stream, REPORT_BYTES + 1)
            now = self._now_us()
            if now - stopped_at >= SETTLE_US:
                raise TimeoutError('arrival_wheels_not_settled')
            last = guard.last
            guard.observe(now // 1000, chunk)
            report = guard.last
            # Exclude partial rounds sampled before STOP and polls with no new frame.
            if report is last or (report.received_ms - max(report.ages_ms)) * 1000 <= stopped_at:
                continue
            stable = stable + 1 if report.counts == previous else 0
            previous = report.counts

    def _drive(self, command, duration_ms, on_increment):
        if type(duration_ms) is not int or duration_ms <= 0:
            raise ValueError("duration_ms must be a positive integer")
        if not self.available:
            raise OSError('start a new DriveLink session before motion')
        self.available = False
        count = 0
        try:
            guard = None if self.capture else self._wait_for_wheels(on_increment)
            previous = next_refresh = self._now_us()
            deadline = previous + duration_ms * 1000
            last_change = previous
            counts = guard.last.counts if guard else None
            while True:
                if guard is not None:
                    chunk = read_available(self.stream, REPORT_BYTES + 1)
                    guard.observe(self._now_us() // 1000, chunk)
                now = self._now_us()
                if now - previous >= WATCHDOG_US:
                    raise TimeoutError("motion refresh missed F405 watchdog")
                if guard is not None:
                    guard.check_age(now // 1000)
                if on_increment is not None:
                    if counts != guard.last.counts:
                        counts, last_change = guard.last.counts, now
                    elif now - last_change >= NO_PROGRESS_US:
                        raise TimeoutError('waypoint_not_reached:no_wheel_progress')
                if now >= deadline:
                    if on_increment is not None:
                        raise TimeoutError('waypoint_not_reached:timeout')
                    break
                if now < next_refresh:
                    wake = min(deadline, next_refresh)
                    if guard is not None:
                        wake = min(wake, now + POLL_US)
                    self.sleep((wake - now) / 1_000_000)
                    continue
                velocity = command()
                if on_increment is not None:
                    if velocity is None:
                        break
                    now = self._now_us()
                    guard.check_age(now // 1000)
                    if now >= deadline or now - previous >= WATCHDOG_US:
                        raise TimeoutError('waypoint_not_reached:late_refresh')
                data = encode_motion(self.sequence, (now // 1000) & 0xFFFFFFFF, *velocity)
                self.stopped = False
                self._send(data)
                count += 1
                previous = now
                next_refresh = now + REFRESH_US
        finally:
            self.stop()
        if on_increment is not None:
            self._confirm_stop(guard)
            if command() is not None:
                raise OSError('arrival_drift_after_stop')
        return count
