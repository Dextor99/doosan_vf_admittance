"""T28. Offline B0 reference increments and a two-segment local model comparison."""
from copy import deepcopy
from dataclasses import dataclass
from time import perf_counter_ns

import numpy as np

from contact_sim.admittance import AdmittanceState, LateralAdmittance
from tasks.task import describe
from .baselines import rank
from .candidates import propose, screen
from .load_model import features, predict, vector


def conventional(task_id, view, cfg, controller, state=AdmittanceState(), attempt=0):
    """One B0 step. The caller owns the admittance state and finite search index."""
    if view is None:
        return None, state
    task = describe(task_id)
    tip = vector(view["vision"]["values"][-1]["tip_m"], (3,))
    force = vector(view["wrist"]["values"][-1]["wrench"], (6,))[:3]
    error = task.target_m-tip
    if task_id == "peg":
        features(view, (0.,)*3, "force")
        law = LateralAdmittance(controller)
        law.restore(state)
        updated = law.step(force)
        cap = cfg["peg_align_cap_m"]
        xy = np.clip(error[:2], -cap, cap) + (
            np.array(updated.offset_task_m[:2])-state.offset_task_m[:2])
        return (*map(float, xy), cfg["peg_advance_m"]), updated
    if task_id == "surface":
        cap = cfg["surface_cap_m"]
        dz = cfg["surface_gain_m_n"]*(sum(task.contact_n)/2+force[2])
        return (task.scale_m, float(np.clip(error[1], -cap, cap)),
                float(np.clip(dz, -cap, cap))), state
    if not 0 <= attempt < len(cfg["search_xy"]):
        return None, state
    step = cfg["placement_step_m"]
    xy = np.clip(error[:2], -step, step)
    if -force[2] > task.contact_n[1]:
        xy = vector(cfg["search_xy"][attempt], (2,))*step
        return (*map(float, xy), 0.), state
    return (*map(float, xy), task.scale_m), state


def projected(view, model, mode, delta):
    """Ideal tracking and last-window mean as a proxy for the next model inputs."""
    wrench = predict(model, mode, 100, view, delta).tolist()
    out = deepcopy(view)
    for channel, field in (("vision", "tip_m"), ("pose", "reference_m"), ("pose", "center_m")):
        values = out[channel]["values"][-1]
        values[field] = (vector(values[field], (3,))+delta).tolist()
    for sample in out["wrist"]["values"]:
        sample["wrench"] = wrench.copy()
    return out


@dataclass(frozen=True)
class Decision:
    method: str
    choice: str | None
    status: str
    elapsed_ns: int
    paths: tuple = ()


def mechanism(task_id, view, peg, menu, analytic, cfg, clock=perf_counter_ns):
    """Charge shared proposal and screening once to each method, never siblings' time."""
    if (cfg["action_release"] is not False or cfg["segments"] != 2 or cfg["segment_ms"] != 100
            or cfg["timeout"] != "B2_or_exit" or not 0 < cfg["budget_ms"] < 100
            or not 0 <= cfg["discount"] <= 1 or not np.isfinite(cfg["empty_value"])):
        raise ValueError("invalid lookahead protocol")
    budget = cfg["budget_ms"]*1_000_000
    start = clock()
    actions = propose(task_id, menu)
    result = screen(task_id, menu, view, actions, peg)
    limits = peg.base["example_limits"] if peg else None
    shared = clock()-start
    decisions = []
    for name in ("G", "B2"):
        start = clock()
        ranking = rank(name, result, task_id, view, analytic, limits)
        cost = shared+clock()-start
        decisions.append(Decision(name, None, "timeout_exit", cost) if cost >= budget else
                         Decision(name, ranking.choice, ranking.status, cost))
    b2 = decisions[-1]
    if b2.status != "ranked":
        return result, (*decisions, Decision("lookahead", b2.choice, b2.status, b2.elapsed_ns))

    start = clock()

    def elapsed():
        return b2.elapsed_ns+clock()-start

    def fallback(cost):
        return result, (*decisions, Decision("lookahead", b2.choice, "timeout_B2", cost))

    scores = {s.action_id: s.value for s in ranking.scores}
    paths = []
    for check in result.allowed:
        a = check.action
        for mode in result.modes:
            cost = elapsed()
            if cost >= budget:
                return fallback(cost)
            future = projected(view, peg.model, mode, a.delta[:3])
            next_set = screen(task_id, menu, future, actions, peg)
            next_rank = rank("B2", next_set, task_id, future, analytic, limits)
            progress = cfg["empty_value"]
            if next_rank.choice is not None:
                chosen = next(c for c in next_set.allowed if c.action.action_id == next_rank.choice)
                progress = chosen.action.delta[2]/analytic["scale_m"][task_id]
            value = scores[a.action_id]+cfg["discount"]*progress
            paths.append(dict(action_id=a.action_id, mode=mode, next_modes="|".join(next_set.modes),
                              next_status=next_rank.status, next_choice=next_rank.choice,
                              first_score=scores[a.action_id], continuation=progress, value=value))
    worst = {k: min(p["value"] for p in paths if p["action_id"] == k) for k in scores}
    choice = min(worst, key=lambda k: (-worst[k], k))
    cost = elapsed()
    if cost >= budget:
        return fallback(cost)
    return result, (*decisions, Decision("lookahead", choice, "ranked", cost, tuple(paths)))
