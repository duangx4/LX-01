"""Bounded controller-side recovery decisions for the handling episode.

Recovery is deliberately narrow: a missing task QR may be reacquired a small
number of times while the vehicle is stopped; transport, odometry, joint and
payload-state faults remain terminal safety stops.  The controller returns
plain dictionaries so the decision can be written into the run event log and
replayed without Supervisor truth.
"""
from __future__ import annotations
from dataclasses import dataclass, field


@dataclass
class RecoveryController:
    qr_retry_limit: int = 2
    state: str = 'running'
    attempts: dict[str, int] = field(default_factory=dict)
    last_decision: dict | None = None

    def __post_init__(self):
        if not isinstance(self.qr_retry_limit, int) or self.qr_retry_limit < 0:
            raise ValueError('invalid qr retry limit')

    def on_fault(self, reason: str, *, payload_locked: bool = False) -> dict:
        if not isinstance(reason, str) or not reason:
            raise ValueError('invalid recovery reason')
        # Once a safety stop has been chosen, later observations cannot prove
        # that the actuator and payload state is recoverable. Keep the state
        # terminal until a new episode constructs a fresh controller.
        if self.state == 'safe_stop':
            decision = {'action': 'safe_stop', 'reason': reason,
                        'attempt': self.attempts.get(reason, 0),
                        'payload_locked': bool(payload_locked)}
            self.last_decision = decision
            return decision
        # A payload or a transport/actuation fault makes an automatic retry
        # unsafe: the controller cannot infer whether the gripper or chassis
        # actually stopped at the intended state.
        terminal = (payload_locked or reason.startswith(('bridge_', 'odo_', 'joint_', 'chassis_'))
                    or reason in {'navigation_timeout', 'arrival_failed', 'parking_envelope_not_contained',
                                   'batch_inventory_mismatch', 'release_failed', 'grasp_lock_failed'})
        if reason == 'qr_timeout' and not terminal:
            attempt = self.attempts.get('qr_timeout', 0) + 1
            self.attempts['qr_timeout'] = attempt
            if attempt <= self.qr_retry_limit:
                self.state = 'retry_qr'
                decision = {'action': 'retry_qr', 'reason': reason, 'attempt': attempt,
                            'max_attempts': self.qr_retry_limit}
                self.last_decision = decision
                return decision
        self.state = 'safe_stop'
        decision = {'action': 'safe_stop', 'reason': reason,
                    'attempt': self.attempts.get(reason, 0),
                    'payload_locked': bool(payload_locked)}
        self.last_decision = decision
        return decision

    def complete(self, stage: str = 'recovery') -> None:
        if not isinstance(stage, str) or not stage:
            raise ValueError('invalid recovery stage')
        if self.state == 'safe_stop':
            raise RuntimeError('recovery already terminal')
        self.state = 'running'

    def snapshot(self) -> dict:
        return {'state': self.state, 'attempts': dict(self.attempts),
                'last_decision': self.last_decision}
