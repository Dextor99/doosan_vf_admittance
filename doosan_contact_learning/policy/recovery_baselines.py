"""Offline V6 single-event baselines. No scheduler, simulator or true state input."""
from dataclasses import dataclass
from math import ceil, copysign, hypot, isfinite

from contact_sim.observation_queue import Decision


def delay_quantile(history_ms, q=.95):
    samples = sorted(history_ms)
    if not samples or not 0 < q <= 1 or any(type(x) is not int or x < 0 for x in samples):
        raise ValueError('invalid completed latency history')
    return samples[ceil(q*len(samples))-1]


@dataclass(frozen=True)
class Rules:
    delay_ms: int
    gain: float = .75
    dead_mm: float = .5
    dead_deg: float = 1.
    cap_mm: float = 2.
    cap_deg: float = 6.
    correction_ms: int = 200
    settle_ms: int = 80
    travel_ms: int = 400
    insert_ms: int = 850
    held_ms: int = 150
    free_ms: int = 150

    def __post_init__(self):
        for k,v in vars(self).items():
            if not isfinite(v) or v < 0 or (k.endswith('_ms') and type(v) is not int):
                raise ValueError(k)
        if not 0 < self.gain <= 1 or not self.cap_mm or not self.cap_deg:
            raise ValueError('invalid proportional limits')

    @property
    def finish_ms(self):
        return self.insert_ms+self.held_ms+self.free_ms


@dataclass(frozen=True)
class Action:
    kind: str
    reason: str
    delta: tuple = (0.,0.,0.)  # mm, mm, degrees


def choose(policy: str, event: Decision | None, rules: Rules):
    """Remaining time at submission must already include any decision overhead."""
    if policy not in ('once','look','retry','exit','B4','B5','W'):
        raise ValueError(policy)
    if event is None:
        return None
    timed = policy in ('B4','B5')
    revisit = rules.settle_ms+rules.delay_ms+rules.correction_ms+rules.finish_ms
    if event.stage == 'A':
        if policy == 'once':
            return Action('direct','once')
        if policy == 'look':
            return Action('look','fixed')
        if timed and event.remaining_ms < 2*rules.travel_ms+revisit:
            if event.remaining_ms >= revisit:
                return Action('look','reserve_for_high_view')
            return Action('direct','insufficient_revisit_time')
        return Action('probe','probe_allowed')
    if policy == 'once' or (policy == 'look' and event.stage == 'B'):
        raise ValueError('unreachable event')
    if event.stage == 'B':
        samples = event.recent_wrench()
        if not samples:
            return Action('exit','missing_probe')
        if sum(r.values[2] for r in samples)/4 < 1:
            return Action('direct','low_force')
        if timed and event.remaining_ms < rules.travel_ms+revisit:
            return Action('direct','insufficient_retreat_time')
        return Action('retreat','probe_contact')
    if event.stage != 'C':
        raise ValueError('unknown stage')
    images = [r for r in event.readings if r.source == 'vision' and r.stage == 'C']
    if policy == 'W' and images:
        raise ValueError('blind branch received new vision')
    x,y,yaw = images[-1].values if images else (None,)*3
    if policy == 'exit' and None in (x,y,yaw):
        return Action('exit','incomplete_view')
    if timed and event.remaining_ms < rules.finish_ms+rules.correction_ms:
        return Action('hold','reserve_release')
    dx = dy = turn = 0.
    proportional = policy == 'B5'
    if x is not None and y is not None:
        length = hypot(x,y)
        if length and length >= (rules.dead_mm if proportional else 2.):
            step = min(rules.cap_mm,rules.gain*length) if proportional else 2.
            dx,dy = -step*x/length,-step*y/length
    if yaw and abs(yaw) >= (rules.dead_deg if proportional else 3.):
        step = min(rules.cap_deg,rules.gain*abs(yaw)) if proportional else 6.
        turn = -copysign(step,yaw)
    if not (dx or dy or turn):
        return Action('hold','no_new_component' if not images else 'deadband_or_mask')
    return Action('correct','proportional' if proportional else 'fixed',(dx,dy,turn))
