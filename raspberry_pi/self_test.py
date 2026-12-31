"""Installation check: exercise the production Pi link entirely in memory."""
from . import __version__
from .bridge_wire import WHEEL_REPORT, decode, decode_motion, encode
from .drive import DriveLink


VELOCITIES = ((32, 0, 0), (-32, 0, 0), (0, 32, 0), (0, -32, 0),
              (0, 0, 150), (0, 0, -150), (16, 0, 0))
# One real C poller round with synthetic stationary replies at +5 ms per slot.
FIRST_RX = bytes.fromhex('a5011000000000f0000000160f00230100000019010000000f01000000050100000022c652d4')
FIRST_STOP = bytes.fromhex('a5010200000000c80000000080a99e87')
FIRST_FORWARD = bytes.fromhex('a50101020000001801000006200000000000e4650f6e')


def _reports():
    payload = decode(FIRST_RX)['payload']
    return [encode(WHEEL_REPORT, i, 240 + 40*i, payload) for i in range(27)]


class _MemoryPort:
    timeout = 0

    def __init__(self, reports):
        self.ms = self.index = 0
        self.reports = reports
        self.writes = []

    def sleep(self, seconds):
        self.ms += round(seconds * 1000)
        if self.ms > 1500:
            raise ValueError('self-test exceeded virtual time budget')

    def reset_input_buffer(self):
        if self.ms != 200 or self.index:
            raise ValueError('unexpected self-test input reset')

    @property
    def in_waiting(self):
        if self.index < len(self.reports) and self.ms >= 240 + 40*self.index:
            return len(self.reports[self.index])
        return 0

    def read(self, size):
        if not size or size != self.in_waiting:
            raise ValueError('unexpected self-test read')
        self.index += 1
        return self.reports[self.index-1]

    def write(self, data):
        self.writes.append((self.ms, data))
        return len(data)


def _exercise(velocity, reports, *, fault=None, stop_ms=1280):
    port = _MemoryPort(reports)
    with DriveLink(port, clock=lambda: port.ms / 1000, sleep=port.sleep) as link:
        try:
            count = link.drive_for(velocity, 1000)
        except OSError as exc:
            if fault is None or fault not in str(exc):
                raise
        else:
            if fault is not None or count != 20:
                raise ValueError(f'unexpected self-test completion: {velocity}')
    expected = [(200, None)]
    if reports:
        expected.append((280, None))
        expected.extend((ms, velocity) for ms in range(280, stop_ms, 50))
    expected.append((stop_ms, None))
    if len(port.writes) != len(expected) or port.writes[0][1] != FIRST_STOP:
        raise ValueError('self-test command count or initial STOP mismatch')
    for seq, ((ms, data), (target_ms, target)) in enumerate(zip(port.writes, expected)):
        message = decode(data)
        actual = None if message['type'] == 2 and not message['payload'] else decode_motion(message)
        if (ms, message['time_ms'], message['seq'], actual) != (target_ms, target_ms, seq, target):
            raise ValueError(f'self-test command mismatch: {velocity}, sequence {seq}')
    if reports and velocity == VELOCITIES[0] and port.writes[2][1] != FIRST_FORWARD:
        raise ValueError('self-test forward frame mismatch')
    return len(port.writes) - (3 if reports else 2)


def self_test():
    reports = _reports()
    if reports[0] != FIRST_RX:
        raise ValueError('self-test C feedback mismatch')
    counts = [_exercise(v, reports) for v in VELOCITIES]
    damaged = reports.copy()
    damaged[2] = damaged[2][:-1] + bytes([damaged[2][-1] ^ 1])
    aborted = {
        'no_rx': _exercise(VELOCITIES[0], [], fault='before start', stop_ms=400),
        'rx_lost': _exercise(VELOCITIES[0], reports[:2], fault='stale', stop_ms=345),
        'crc': _exercise(VELOCITIES[0], damaged, fault='corrupt', stop_ms=320),
    }
    return {'ok': True, 'scope': 'Pi_memory_only', 'pi_version': __version__,
            'segment_ms': 1000, 'motion_frames': counts, 'motion_frames_before_abort': aborted}
