"""Offline T30 labels. Only independent measurements and frozen scoring scales enter."""
from math import isfinite, isclose

import numpy as np


def ticks(seconds, dt):
    n = round(seconds/dt)
    if n < 1 or not isclose(n*dt, seconds, abs_tol=1e-12, rel_tol=0):
        raise ValueError("nonintegral measurement clock")
    return n


def label(cfg, *, history_best_m, fit_m, depth_m, lateral_n, bending_nm, stop, violation=False):
    """One branch. Positions include the terminal sample, loads are left solves."""
    for k in ("target_m", "min_gain_m", "hold_s", "horizon_s", "first_s", "dt_s",
              "lateral_n", "bending_nm", "retreat_m_s", "cost_weight", "failure_weight"):
        if not isfinite(cfg[k]) or cfg[k] <= 0:
            raise ValueError("invalid scale "+k)
    wc, wf = cfg["cost_weight"], cfg["failure_weight"]
    dt, target = cfg["dt_s"], cfg["target_m"]
    total, first, hold = (ticks(cfg[k], dt) for k in ("horizon_s", "first_s", "hold_s"))
    if (wf <= 1+wc or first > total or hold > total or cfg["min_gain_m"] > target
            or not isfinite(history_best_m) or history_best_m < 0):
        raise ValueError("invalid horizon, failure precedence or prefix")
    depth, fit, lateral, bending = (np.asarray(x, dtype=float)
                                    for x in (depth_m, fit_m, lateral_n, bending_nm))
    n = depth.size-1
    if (not 0 < n <= total or depth.shape != (n+1,) or fit.shape != depth.shape
            or lateral.shape != (n,) or bending.shape != (n,)
            or not all(np.isfinite(x).all() for x in (depth, fit, lateral, bending))
            or min(fit.min(), lateral.min(), bending.min()) < 0
            or np.any(fit > np.maximum(depth, 0.)+1e-12)):
        raise ValueError("invalid branch measurements")
    if stop not in ("horizon", "completed", "empty", "load_violation", "invalid_observation",
                    "timeout", "tracking_failure", "lost_contact", "dropped", "invalid_geometry"):
        raise ValueError("unknown termination")
    if stop == "horizon" and n != total:
        raise ValueError("truncated horizon")

    # Count intervals, not samples. Reaching once cannot certify the final hold.
    reached = fit >= target
    misses = np.flatnonzero(~reached)
    tail = n-int(misses[-1])-1 if misses.size else n
    tail = max(0, tail)
    prefix = np.cumsum(reached, dtype=int)
    stable = (len(fit) > hold and
              np.any(prefix[hold:]-np.r_[0, prefix[:-(hold+1)]] == hold+1))
    failure = "" if stop in ("horizon", "completed") else stop
    if violation or stop == "load_violation" or lateral.max() > cfg["lateral_n"] or bending.max() > cfg["bending_nm"]:
        failure = "load_violation"
    elif not failure and stable and tail < hold:
        failure = "dropped"
    elif not failure and stop == "completed" and tail < hold:
        raise ValueError("unverified completion")
    completed = tail >= hold and not failure
    maximum = np.maximum.accumulate(np.minimum(fit, target))
    initial = min(target, max(history_best_m, fit[0]))
    one = max(initial, maximum[min(n, first)])
    final = max(initial, maximum[-1])
    gain = final-one
    event = not failure and (completed or gain >= cfg["min_gain_m"]
                             or isclose(gain, cfg["min_gain_m"], rel_tol=0, abs_tol=1e-15))

    retreat = np.maximum(-np.diff(depth), 0.)
    components = (lateral/cfg["lateral_n"], bending/cfg["bending_nm"],
                  retreat/(dt*cfg["retreat_m_s"]), np.ones(n))
    observed = float(sum(np.minimum(x, 1.).sum() for x in components)/(4*total))
    padding = (total-n)/total if failure else 0.
    cost = observed+padding
    reward = (final-initial)/target-wc*cost-wf*bool(failure)
    return dict(p0=initial/target, p1=one/target, ph=final/target, current=min(1., fit[-1]/target),
                first_current=min(1., fit[min(n, first)]/target), later_gain_m=gain,
                first_depth_m=depth[min(n, first)], final_depth_m=depth[-1],
                first_impulse_ns=lateral[:first].sum()*dt, impulse_ns=lateral.sum()*dt,
                retreat_m=retreat.sum(), final_retreat_m=max(0., depth.max()-depth[-1]),
                first_reach_s=float(np.argmax(reached)*dt) if reached.any() else None,
                final_hold_s=tail*dt, elapsed_s=n*dt, completed=bool(completed),
                failure=failure, failed=int(bool(failure)), observed_cost=observed,
                padding=padding, C=cost, Y=float(reward), E=int(event))


def relative(rows, allowed, b2, trials):
    """A single state and phase, paired by disturbance before averaging."""
    ids = set(allowed)
    if (len(ids) != len(allowed) or len(set(trials)) != len(trials) or not trials
            or (ids and b2 not in ids) or (not ids and b2)):
        raise ValueError("invalid frozen set or trial schedule")
    index = {(r["trial"], r["first"]): r for r in rows}
    if len(index) != len(rows) or set(index) != {(t, a) for t in trials for a in ids}:
        raise ValueError("duplicate or missing matched branch")
    return [dict(r, A=r["Y"]-index[r["trial"], b2]["Y"]) for r in rows]
