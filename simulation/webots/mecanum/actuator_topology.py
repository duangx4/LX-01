"""LX-01 V0.5 logical routing of Webots motor calls; no CAN/PWM electrical model."""
from copy import deepcopy
import json
import math


CHANNELS = {
    'wheel_fl': {'interface': 'CAN1', 'actuator': 'M1', 'node': 1},
    'wheel_fr': {'interface': 'CAN1', 'actuator': 'M3', 'node': 3},
    'wheel_rl': {'interface': 'CAN1', 'actuator': 'M2', 'node': 2},
    'wheel_rr': {'interface': 'CAN1', 'actuator': 'M4', 'node': 4},
    'arm_lift': {'interface': 'CAN1', 'actuator': 'lift', 'node': None},
    'arm_reach': {'interface': 'CAN1', 'actuator': 'reach', 'node': None},
    'arm_yaw': {'interface': 'CAN2', 'actuator': 'M7', 'node': None},
    'arm_grip': {'interface': 'PWM', 'actuator': 'S3', 'pin': 'PC6', 'timer': 'TIM3_CH1'},
    'tray_yaw': {'interface': 'PWM', 'actuator': 'S1', 'pin': 'PC7', 'timer': 'TIM3_CH2'},
}


def profile():
    return {
        'revision': 'lx01-pinout-v0.5',
        'source': 'docs/planning/电路组主控板引脚表.md',
        'buses': {'CAN1': {'rx': 'PB8', 'tx': 'PB9', 'transceiver': 'green_module_1'},
                  'CAN2': {'rx': 'PB12', 'tx': 'PB13', 'transceiver': 'green_module_2'}},
        'channels': deepcopy(CHANNELS),
        'reserved': {'PB0': {'timer': 'TIM3_CH3', 'enabled': False}},
        'scope': 'logical motor routing only; CAN arbitration/frames/latency, electrical pins, PWM pulse widths and servo linkage/torque are not simulated; lift/reach/M7 node IDs are unassigned',
    }


class ActuatorRouter:
    def __init__(self, config, clock, path):
        if config != profile():
            raise ValueError('unsupported actuator topology')
        self.config = deepcopy(config)
        self.clock, self.path = clock, path
        self.devices = {}
        self.counts = {}
        self.sequence = 0
        self.rejected = 0
        self.stream = path.open('w', encoding='utf-8')

    def bind(self, name, device):
        if name not in self.config['channels'] or device is None:
            self.rejected += 1
            raise ValueError('unassigned_or_reserved_actuator:' + name)
        if name not in self.devices:
            self.devices[name] = RoutedMotor(self, name, device)
        return self.devices[name]

    def record(self, name, method, value):
        self.sequence += 1
        self.counts[name] = self.counts.get(name, 0) + 1
        row = {'seq': self.sequence, 'time_s': self.clock(), 'device': name,
               'method': method, 'value': value, 'route': self.config['channels'][name]}
        self.stream.write(json.dumps(row, allow_nan=False) + '\n')

    def snapshot(self):
        if not self.stream.closed: self.stream.flush()
        return {'revision': self.config['revision'], 'bound_devices': sorted(self.devices),
                'command_counts': dict(self.counts), 'commands': self.sequence,
                'rejected': self.rejected, 'capture_path': self.path.name,
                'scope': self.config['scope']}

    def close(self):
        self.stream.close()


class RoutedMotor:
    def __init__(self, router, name, device):
        self.router, self.name, self.device = router, name, device

    def getMaxVelocity(self):
        return self.device.getMaxVelocity()

    def _send(self, method, value):
        velocity_mode = method == 'setPosition' and self.name.startswith('wheel_') and value == math.inf
        if not velocity_mode and not math.isfinite(value):
            self.router.rejected += 1
            raise ValueError('nonfinite_actuator_command')
        getattr(self.device, method)(value)
        self.router.record(self.name, method, 'velocity_mode' if velocity_mode else value)

    def setPosition(self, value):
        self._send('setPosition', value)

    def setVelocity(self, value):
        self._send('setVelocity', value)


def audit_capture(path, config, *, require_all=True):
    counts = {}
    reserved_commands = 0
    valid = config == profile()
    previous = -math.inf
    count = 0
    with path.open(encoding='utf-8') as stream:
        for line in stream:
            row = json.loads(line)
            count += 1
            name = row.get('device')
            route = CHANNELS.get(name)
            if isinstance(row.get('route'), dict) and row['route'].get('pin') == 'PB0':
                reserved_commands += 1
            value = row.get('value')
            value_ok = (isinstance(value, (int, float)) and math.isfinite(value)) or (
                value == 'velocity_mode' and name in CHANNELS and name.startswith('wheel_') and row.get('method') == 'setPosition')
            valid = valid and route is not None and row.get('route') == route and value_ok
            valid = valid and row.get('seq') == count and row.get('method') in ('setPosition', 'setVelocity')
            now = row['time_s']
            valid = valid and math.isfinite(now) and now >= previous
            previous = now
            counts[name] = counts.get(name, 0) + 1
    return {'ok': bool(valid and count and (not require_all or set(counts) == set(CHANNELS))),
            'commands': count, 'command_counts': counts, 'all_nine_actuators_commanded': set(counts) == set(CHANNELS),
            'pb0_commands': reserved_commands}
