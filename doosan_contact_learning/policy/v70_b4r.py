"""Offline B4-R-style periodic bounded objective; no robot command interface.

Coordinates/scales belong to the caller. The model is frozen and maps the 19
normalized features [pose(6), wrench(6), increment(6), 1] to scaled wrench.
"""
from dataclasses import dataclass

import numpy as np
from scipy.optimize import lsq_linear

from contact_sim.observation_queue import project


def _array(x, shape, label):
    x = np.asarray(x, dtype=float)
    if x.shape != shape or not np.isfinite(x).all():
        raise ValueError(f'{label} must be finite with shape {shape}')
    return x


@dataclass(frozen=True)
class Action:
    status: str
    increment: tuple | None
    vision_sample_ms: int | None = None
    wrench_sample_ms: int | None = None
    objective: float | None = None
    saturated: bool = False
    axial_target: float | None = None


@dataclass(frozen=True)
class ObservedAction:
    action: Action
    pose: tuple | None
    pose_sample_ms: int | None


def axial_target(wrench, *, increment, limit, reaction_sign):
    """Return a six-axis goal in scaled units; sign points against insertion.

    For a negative reaction sign this is max(current_fz - increment, -limit).
    Numerical scales, sign and thresholds must be specified by the caller.
    """
    w = _array(wrench, (6,), 'wrench')
    if (not np.isfinite(increment) or not np.isfinite(limit) or increment <= 0
            or limit <= 0 or reaction_sign not in (-1, 1)):
        raise ValueError('invalid axial goal settings')
    target = np.zeros(6)
    target[2] = reaction_sign * min(reaction_sign * w[2] + increment, limit)
    return target


def choose(frames, *, now_ms, deadline_ms, max_age_ms, model, pose, target_z,
           force_target, lower, upper, vision_weight, blind=False, axial_settings=None):
    """Solve one normalized 4-DOF decision with four bounded variables.

    Pose is x,y,z in mm and yaw / 0.1 rad; vision is target x,y in mm and
    yaw / 0.1 rad. Wrench frames and model output use the same fixed scales.
    Caller handles motion, clock integrity, limits, and independent scoring.
    """
    if type(blind) is not bool:
        raise ValueError('blind must be bool')
    g = _array(model, (6, 19), 'model')
    p = _array(pose, (4,), 'pose')
    lo = _array(lower, (4,), 'lower')
    hi = _array(upper, (4,), 'upper')
    target = _array(force_target, (6,), 'force_target')
    if not np.isfinite(target_z) or not np.isfinite(vision_weight) or vision_weight <= 0:
        raise ValueError('invalid target or weight')
    if np.any(lo >= hi):
        raise ValueError('each lower bound must be below upper bound')
    decision = project(frames, stage='C', now_ms=now_ms, deadline_ms=deadline_ms,
                       max_age_ms=max_age_ms, blind=blind)
    if decision is None:
        return Action('deadline', None)
    if blind:
        return Action('vision_masked', None)
    vision = [r for r in decision.readings if r.source == 'vision' and None not in r.values]
    wrench = [r for r in decision.readings if r.source == 'wrench']
    if not wrench:
        return Action('wrench_unavailable', None)
    if not vision:
        return Action('vision_unavailable', None)
    v, w = vision[-1], wrench[-1]
    wv = _array(w.values, (6,), 'wrench')
    vv = _array(v.values, (3,), 'vision')
    if axial_settings is not None:
        target = axial_target(wv, **axial_settings)
    p6 = np.array([p[0], p[1], p[2], 0., 0., p[3]])
    f0 = np.r_[p6, wv, np.zeros(6), 1.]
    index = [0, 1, 2, 5]
    force_matrix = g[:, np.array(index) + 12]
    force_rhs = target - g @ f0
    visual_goal = np.array([vv[0], vv[1], target_z, vv[2]])
    a = np.vstack((force_matrix, np.sqrt(vision_weight) * np.eye(4)))
    b = np.r_[force_rhs, np.sqrt(vision_weight) * (visual_goal - p)]
    if not np.isfinite(a).all() or not np.isfinite(b).all():
        return Action('solver_failure', None, v.sample_ms, w.sample_ms)
    try:
        solution = lsq_linear(a, b, bounds=(lo, hi), method='trf', tol=1e-10, max_iter=100)
    except (ValueError, FloatingPointError, np.linalg.LinAlgError):
        return Action('solver_failure', None, v.sample_ms, w.sample_ms)
    if not solution.success or not np.isfinite(solution.x).all():
        return Action('solver_failure', None, v.sample_ms, w.sample_ms)
    residual = a @ solution.x - b
    return Action('ok', tuple(float(x) for x in solution.x), v.sample_ms, w.sample_ms,
                  float(residual @ residual), bool(np.any(solution.active_mask)), float(target[2]))


def choose_observed(frames, *, now_ms, deadline_ms, max_age_ms, **kwargs):
    """Apply the same arrival/age checks to the 4-DOF tracking input."""
    decision = project(frames, stage='C', now_ms=now_ms, deadline_ms=deadline_ms,
                       max_age_ms=max_age_ms)
    if decision is None:
        return ObservedAction(Action('deadline', None), None, None)
    tracking = [r for r in decision.readings if r.source == 'tracking']
    if not tracking:
        return ObservedAction(Action('tracking_unavailable', None), None, None)
    t = tracking[-1]
    result = choose(frames, now_ms=now_ms, deadline_ms=deadline_ms,
                    max_age_ms=max_age_ms, pose=t.values, **kwargs)
    return ObservedAction(result, t.values, t.sample_ms)
