"""Offline only. Task-specific metrology supplies qualified progress and final state."""
from dataclasses import dataclass
from math import isfinite


@dataclass(frozen=True)
class Measurement:
    progress: float
    cost: float
    endpoint_qualified: bool
    failure: str = ""


def evaluate(trajectory):
    if not trajectory:
        raise ValueError("missing independent measurements")
    for row in trajectory:
        if (not isinstance(row, Measurement) or type(row.endpoint_qualified) is not bool
                or not isinstance(row.failure, str)
                or any(type(x) not in (float, int) or not isfinite(x)
                       for x in (row.progress, row.cost))
                or not 0 <= row.progress <= 1 or row.cost < 0):
            raise ValueError("invalid measurement")
    failure = next((r.failure for r in trajectory if r.failure), "")
    final = trajectory[-1]
    return dict(progress=final.progress, peak_progress=max(r.progress for r in trajectory),
                cost=sum(r.cost for r in trajectory),
                completed=final.endpoint_qualified and not failure, failure=failure)
