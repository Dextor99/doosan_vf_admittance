"""Pure, replayable V6 policy input projection. Times are integer simulation ms."""
from dataclasses import dataclass
from math import isfinite

WIDTH = {'vision': 3, 'wrench': 6, 'tracking': 4}
STAGES = ('A','B','C')


@dataclass(frozen=True, slots=True)
class Frame:
    source: str
    serial: int
    sample_ms: int
    arrival_ms: int
    values: tuple
    stage: str = 'A'
    clock_offset_ms: int = 0  # source clock minus simulation clock
    valid: bool = True


@dataclass(frozen=True, slots=True)
class Reading:
    source: str
    sample_ms: int
    arrival_ms: int
    values: tuple
    stage: str


@dataclass(frozen=True, slots=True)
class Decision:
    stage: str
    now_ms: int
    remaining_ms: int
    readings: tuple[Reading, ...]

    def recent_wrench(self):
        samples = tuple(r for r in self.readings if r.source == 'wrench')
        return samples[-4:] if len(samples) >= 4 else ()


def project(frames, *, stage, now_ms, deadline_ms, max_age_ms, stopped=False, blind=False):
    """Expose only arrived authorized feedback, never a parent or future schedule."""
    if stopped:
        return None
    if stage not in STAGES or any(type(t) is not int or t < 0 for t in (now_ms,deadline_ms)):
        raise ValueError('invalid event')
    if now_ms >= deadline_ms:
        return None  # no time to start another action, separate from acceptance
    if any(type(max_age_ms[k]) is not int or max_age_ms[k] < 0 for k in WIDTH):
        raise ValueError('invalid age')
    seen = {}
    for f in frames:
        if f.arrival_ms > now_ms:
            continue
        if f.stage not in STAGES or STAGES.index(f.stage) > STAGES.index(stage):
            continue
        if blind and f.source == 'vision' and f.stage == 'C':
            continue
        if not f.valid or f.source not in WIDTH:
            continue
        if any(type(x) is not int for x in (f.serial,f.sample_ms,f.arrival_ms,f.clock_offset_ms)):
            raise ValueError('invalid clock or serial')
        sample = f.sample_ms-f.clock_offset_ms
        if not 0 <= sample <= f.arrival_ms:
            raise ValueError('inconsistent clock')
        if now_ms-sample > max_age_ms[f.source]:
            continue
        if len(f.values) != WIDTH[f.source]:
            raise ValueError('invalid shape')
        if any(v is not None and (type(v) not in (int,float) or not isfinite(v)) for v in f.values):
            raise ValueError('invalid reading')
        if f.source != 'vision' and None in f.values:
            continue
        key = (f.source,f.serial)
        reading = Reading(f.source,sample,f.arrival_ms,tuple(f.values),f.stage)
        if key in seen:
            old = seen[key]
            if (old.stage,old.sample_ms,old.values) != (reading.stage,sample,reading.values):
                raise ValueError('conflicting duplicate')
            if old.arrival_ms <= f.arrival_ms:
                continue
        seen[key] = reading
    readings = tuple(sorted(seen.values(),key=lambda r:(r.sample_ms,r.source,r.arrival_ms)))
    if len({(r.source,r.sample_ms) for r in readings}) != len(readings):
        raise ValueError('multiple samples at one source tick')
    return Decision(stage,now_ms,deadline_ms-now_ms,readings)
