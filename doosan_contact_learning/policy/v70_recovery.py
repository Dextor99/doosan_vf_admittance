"""Offline, bounded vision-loss wait state machine. No actuator interface."""
from dataclasses import dataclass
from math import isfinite


@dataclass(frozen=True)
class RecoveryDecision:
    state: str
    reason: str
    retries: int


def seating_transition(*, now_ms, deadline_ms, state, observed_depth_mm,
                       seating_since_ms, dwell_ms=150, release_window_ms=150):
    """Gate simulated release using only the arrived pose and controller state.

    Any observation loss or upward motion restarts the seating dwell. The
    release window must finish strictly before the simulation deadline.
    """
    if type(now_ms) is not int or type(deadline_ms) is not int or now_ms >= deadline_ms:
        raise ValueError('invalid seating clock')
    if type(dwell_ms) is not int or type(release_window_ms) is not int or dwell_ms <= 0 or release_window_ms <= 0:
        raise ValueError('invalid duration')
    if seating_since_ms is not None and (type(seating_since_ms) is not int or not 0 <= seating_since_ms <= now_ms):
        raise ValueError('invalid seating start')
    if observed_depth_mm is not None and not isfinite(observed_depth_mm):
        raise ValueError('invalid observed depth')
    if state != 'run' or observed_depth_mm is None or observed_depth_mm > -9.8:
        return None, False, None
    if seating_since_ms is None:
        return now_ms, False, None
    if now_ms - seating_since_ms < dwell_ms:
        return seating_since_ms, False, None
    if now_ms + release_window_ms >= deadline_ms:
        return seating_since_ms, False, 'insufficient_release_time'
    return seating_since_ms, True, None


class VisionRecovery:
    """Hold during one bounded vision loss; only a new arrived frame may resume."""
    def __init__(self, *, wait_ms, max_recoveries=1):
        if type(wait_ms) is not int or wait_ms <= 0 or type(max_recoveries) is not int or max_recoveries < 0:
            raise ValueError('invalid recovery limits')
        self.wait_ms, self.max_recoveries = wait_ms, max_recoveries
        self.state, self.retries, self.loss_ms, self.last_ms = 'run', 0, None, None

    def step(self, *, now_ms, deadline_ms, status, vision_sample_ms=None):
        if type(now_ms) is not int or type(deadline_ms) is not int or now_ms < 0 or deadline_ms < 0:
            raise ValueError('invalid clock')
        if self.last_ms is not None and now_ms <= self.last_ms:
            raise ValueError('decision times must increase')
        if vision_sample_ms is not None and (type(vision_sample_ms) is not int or
                                              not 0 <= vision_sample_ms <= now_ms):
            raise ValueError('invalid vision sample time')
        self.last_ms = now_ms
        if self.state == 'exit':
            return RecoveryDecision('exit', 'terminal', self.retries)
        if now_ms >= deadline_ms or status == 'deadline':
            self.state = 'exit'
            return RecoveryDecision('exit', 'deadline', self.retries)
        if status not in ('ok', 'vision_unavailable'):
            self.state = 'exit'
            return RecoveryDecision('exit', status, self.retries)
        if self.state == 'run':
            if status == 'ok':
                return RecoveryDecision('run', 'ok', self.retries)
            if self.retries >= self.max_recoveries:
                self.state = 'exit'
                return RecoveryDecision('exit', 'recovery_limit', self.retries)
            self.loss_ms = now_ms
            self.state = 'hold'
            return RecoveryDecision('hold', 'vision_loss', self.retries)
        # At the exact timeout boundary no new control action is permitted.
        if now_ms - self.loss_ms >= self.wait_ms:
            self.state = 'exit'
            return RecoveryDecision('exit', 'vision_timeout', self.retries)
        if status == 'ok' and vision_sample_ms is not None and vision_sample_ms >= self.loss_ms:
            self.retries += 1
            self.state, self.loss_ms = 'run', None
            return RecoveryDecision('run', 'vision_restored', self.retries)
        return RecoveryDecision('hold', 'await_fresh_vision', self.retries)
