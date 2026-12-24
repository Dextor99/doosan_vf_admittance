"""Offline P5 check for four fixed observation plans in one cost unit."""
from math import isfinite, isnan

ORDER = ('VM', 'V', 'M', 'blind')


def switch_windows(bounds):
    """Guaranteed half-open budget windows under interval uncertainty.

    The keys are the plans that must be affordable. Each other plan must
    be unaffordable. Empty windows are None, not an infeasibility verdict.
    """
    if set(bounds) != set(ORDER):
        raise ValueError('four plan bounds required')
    for lo, hi in bounds.values():
        if isnan(lo) or isnan(hi) or not 0 <= lo <= hi:
            raise ValueError('invalid threshold bounds')
    windows = {}
    for j in range(1,4):
        left = max(bounds[k][1] for k in ORDER[:j])
        right = min(bounds[k][0] for k in ORDER[j:])
        windows[ORDER[:j]] = (left,right) if left < right else None
    return windows


def classify(bounds):
    """Classify existence of all three windows for independent threshold ranges."""
    if all(switch_windows(bounds).values()):
        return 'GUARANTEED'
    # A strictly increasing tuple exists iff every earlier lower bound
    # is below every later upper bound and the first three can be finite.
    for j, k in enumerate(ORDER[:-1]):
        if not isfinite(bounds[k][0]) or any(bounds[k][0] >= bounds[t][1] for t in ORDER[j+1:]):
            return 'IMPOSSIBLE'
    return 'UNKNOWN'
