"""Offline V1 examples. No plant, file lookup, scoring truth or hardware access."""
from dataclasses import dataclass
from math import hypot, isfinite

from contact_sim.frames import validate_units
from experiments.decision_data import project
from .task import Description
from .local import validate_v1


@dataclass(frozen=True)
class Observation:
    frame: str
    reference_point: str
    tip_m: tuple
    half_width_m: tuple
    wrench_history: tuple
    relative_s: tuple
    reference_m: tuple
    error_m: tuple
    ages_s: tuple
    skew_s: float


def observe(messages, step, dt_s, limits, *, frame, reference_point, units):
    validate_units(units)
    view = project(messages, step, dt_s, limits)
    if view is None:
        return None
    vision = view["vision"]["values"][-1]
    pose = view["pose"]["values"][-1]
    wrist = view["wrist"]
    return Observation(frame, reference_point, tuple(vision["tip_m"]), tuple(vision["half_width_m"]),
                       tuple(tuple(v["wrench"]) for v in wrist["values"]),
                       tuple(wrist["relative_s"]), tuple(pose["reference_m"]),
                       tuple(pose["error_m"]),
                       tuple(view[k]["age_s"] for k in ("vision", "wrist", "pose")),
                       view["skew_s"])


@dataclass(frozen=True)
class Candidate:
    action_id: str
    delta: tuple


def propose(task: Description, obs: Observation | None):
    if obs is None:
        return ()
    if (obs.frame, obs.reference_point) != (task.frame, task.reference_point):
        raise ValueError("frame or reference point mismatch")
    step = task.scale_m
    advance = tuple(step*x for x in task.advance_axis)
    result = [Candidate("advance", advance + (0.,)*3)]
    # Correct the largest transverse discrepancy, ties in local axis order.
    error = [0. if along else target-estimate for along, target, estimate in
             zip(task.advance_axis, task.target_m, obs.tip_m)]
    if task.advance_axis[0]:
        # Surface normal adjustment uses measured reaction along local -Z.
        force = -obs.wrench_history[-1][2]
        lo, hi = task.contact_n
        error[2] = step if force < lo else -step if force > hi else 0.
    axis = max(range(3), key=lambda i: abs(error[i]))
    if error[axis]:
        delta = list(advance) + [0.]*3
        delta[axis] = max(-step, min(step, error[axis]))
        result.append(Candidate("correct", tuple(delta)))
    result.append(Candidate("retreat", tuple(-x for x in advance) + (0.,)*3))
    for action in result:
        validate_v1(task, action.delta)
    return tuple(result)


@dataclass(frozen=True)
class Check:
    action: Candidate
    allowed: bool
    margin_m: float | None
    reason: str


@dataclass(frozen=True)
class Screen:
    task: Description
    observation: Observation | None
    model: str | None
    calibration: str | None
    checks: tuple
    exit_reason: str


def screen(task, obs, candidates, model=None, calibration=None):
    """Only the named test double supports positive decisions in this module."""
    menu = propose(task, obs)
    if sorted(candidates, key=lambda a: a.action_id) != sorted(menu, key=lambda a: a.action_id):
        raise ValueError("candidate menu mismatch")
    reason = ""
    if obs is None:
        reason = "invalid_observation"
    elif model != "fixture_step_v1":
        reason = "invalid_model"
    elif calibration != "fixture_cal_v1":
        reason = "invalid_calibration"
    checks = []
    for action in menu:
        margin = None if reason else 1.1*task.scale_m - hypot(*action.delta[:3])
        rejection = reason or ("step_limit" if margin < 0 else "")
        checks.append(Check(action, not rejection, margin, rejection))
    if not any(c.allowed for c in checks):
        reason = reason or "empty_set"
    return Screen(task, obs, model, calibration, tuple(checks), reason)


FEATURES = ("dx_m", "dy_m", "dz_m", "rx_rad", "ry_rad", "rz_rad",
            "mx", "my", "mz", "mrx", "mry", "mrz", "advance_ratio", "margin_ratio",
            "tip_x_m", "tip_y_m", "tip_z_m", "fx_n", "fy_n", "fz_n",
            "tx_nm", "ty_nm", "tz_nm", "vision_age_s", "wrist_age_s", "pose_age_s")


@dataclass(frozen=True)
class Decision:
    scores: tuple
    choice: str | None
    exit_reason: str


def rank(result, predict=None):
    """A predictor sees only a fixed-order feature tuple and returns one scalar."""
    scores = []
    task = result.task
    for check in result.checks:
        if not check.allowed:
            continue
        action = check.action
        advance = sum(x*y for x, y in zip(action.delta, task.advance_axis))/task.scale_m
        obs = result.observation
        features = (action.delta + task.dof_mask + (advance, check.margin_m/task.scale_m)
                    + obs.tip_m + obs.wrench_history[-1] + obs.ages_s)
        score = advance if predict is None else predict(features)
        if type(score) not in (int, float) or not isfinite(score):
            raise ValueError("invalid score")
        scores.append((action.action_id, score))
    if not scores:
        return Decision((), None, result.exit_reason or "empty_set")
    best = min(scores, key=lambda item: (-item[1], item[0]))
    return Decision(tuple(scores), best[0], "")


@dataclass(frozen=True)
class Execution:
    references_m: tuple
    controller_log: tuple
    status: str


def execute(result, decision):
    """Four reference ticks with a dry-run logger, no controller or plant."""
    if result.exit_reason:
        return Execution((), (), result.exit_reason)
    allowed = {c.action.action_id: c.action for c in result.checks if c.allowed}
    if decision.choice not in allowed or decision.exit_reason:
        return Execution((), (), "not_allowed")
    delta = allowed[decision.choice].delta
    validate_v1(result.task, delta)
    start = result.observation.reference_m
    refs = tuple(tuple(x+d*i/4 for x, d in zip(start, delta)) for i in range(1, 5))
    return Execution(refs, tuple((i, "reference_only") for i in range(1, 5)), "dry_run")
