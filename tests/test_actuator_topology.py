"""Logical LX-01 interface routing; no physical buses or actuators accessed."""
import json
import math
from pathlib import Path
import tempfile
import unittest
from simulation.webots.mecanum.actuator_topology import ActuatorRouter, CHANNELS, profile, audit_capture


class Motor:
    def __init__(self): self.calls = []
    def getMaxVelocity(self): return 1.
    def setPosition(self, value): self.calls.append(('setPosition', value))
    def setVelocity(self, value): self.calls.append(('setVelocity', value))


class ActuatorTopologyTests(unittest.TestCase):
    def test_routes_real_device_calls_and_replays_both_buses_and_pwm(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp)/'commands.jsonl'
            router = ActuatorRouter(profile(), lambda: 1., path)
            try:
                for name in CHANNELS:
                    motor = Motor()
                    router.bind(name, motor).setPosition(.01)
                    self.assertEqual(motor.calls, [('setPosition', .01)])
                self.assertEqual(router.snapshot()['commands'], 9)
            finally: router.close()
            self.assertTrue(audit_capture(path, profile())['ok'])
            rows = [json.loads(s) for s in path.read_text().splitlines()]
            self.assertEqual(sum(r['route']['interface']=='CAN1' for r in rows), 6)
            self.assertEqual([r['device'] for r in rows if r['route']['interface']=='CAN2'], ['arm_yaw'])
            self.assertEqual([r['route']['pin'] for r in rows if r['route']['interface']=='PWM'], ['PC6', 'PC7'])
            self.assertEqual(CHANNELS['wheel_fr']['node'], 3)
            self.assertEqual(CHANNELS['wheel_rl']['node'], 2)

    def test_reserved_pin_and_nonfinite_commands_never_reach_motor(self):
        with tempfile.TemporaryDirectory() as tmp:
            router = ActuatorRouter(profile(), lambda: 0., Path(tmp)/'commands.jsonl')
            motor = Motor()
            try:
                for name in ('PB0', 'arm_grip_b'):
                    with self.assertRaises(ValueError): router.bind(name, motor)
                grip = router.bind('arm_grip', motor)
                for value in (math.nan, math.inf, -math.inf):
                    with self.assertRaises(ValueError): grip.setPosition(value)
                self.assertEqual(motor.calls, [])
                wheel = router.bind('wheel_fl', motor)
                wheel.setPosition(math.inf)
                self.assertEqual(motor.calls, [('setPosition', math.inf)])
            finally: router.close()

    def test_audit_rejects_route_tampering_and_missing_actuators(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp)/'commands.jsonl'
            router = ActuatorRouter(profile(), lambda: 0., path)
            router.bind('arm_grip', Motor()).setPosition(0.)
            router.close()
            self.assertFalse(audit_capture(path, profile())['ok'])
            self.assertTrue(audit_capture(path, profile(), require_all=False)['ok'])
            row = json.loads(path.read_text())
            row['route']['pin'] = 'PB0'
            path.write_text(json.dumps(row)+'\n')
            report = audit_capture(path, profile(), require_all=False)
            self.assertFalse(report['ok'])
            self.assertEqual(report['pb0_commands'], 1)

    def test_generated_handling_world_has_one_grip_and_reserved_pb0(self):
        from simulation.webots.mecanum.scene import generate
        with tempfile.TemporaryDirectory() as tmp:
            paths, _, _ = generate(tmp, handling=True, lidar_model='stl19p')
            scene = json.loads(paths['scene'].read_text(encoding='utf-8'))
            world = paths['world'].read_text(encoding='utf-8')
            self.assertEqual(scene['actuator_topology'], profile())
            self.assertEqual(world.count('name "arm_grip"'), 1)
            self.assertNotIn('name "arm_grip_b"', world)
            self.assertFalse(scene['actuator_topology']['reserved']['PB0']['enabled'])
            self.assertEqual(scene['lidar_installation']['count'], 1)
