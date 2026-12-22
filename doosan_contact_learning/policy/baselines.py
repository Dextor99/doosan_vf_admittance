"""T27 offline rankings. G uses lexicographic keys, never a weighted tie approximation."""
from dataclasses import dataclass
from math import isfinite

import numpy as np

from tasks.task import describe
from .candidates import Screen, screen
from .envelope import Bounds
from .load_model import vector


@dataclass(frozen=True)
class Score:
    action_id: str
    progress: float
    correction: float
    residual: float
    margin: float | None
    value: float | None

    def key(self):
        if self.value is None:
            return (-self.progress, self.residual, self.action_id)
        return (-self.value, self.action_id)


@dataclass(frozen=True)
class Ranking:
    method: str
    result: Screen
    choice: str | None
    scores: tuple

    @property
    def status(self):
        return "ranked" if self.scores else "empty" if self.choice is None else "single"


def rank(method, result, task_id, view, cfg, limits):
    if method not in ("B1", "B2", "G") or cfg["action_release"] is not False:
        raise ValueError("invalid offline baseline")
    allowed = result.allowed
    if len(allowed) < 2:
        return Ranking(method, result, allowed[0].action.action_id if allowed else None, ())

    task = describe(task_id)
    scale = cfg["scale_m"][task_id]
    weights = vector([cfg["margin_weight"], cfg["correction_weight"]], (2,))
    if not isfinite(scale) or scale <= 0 or min(weights) < 0:
        raise ValueError("invalid scoring parameters")
    axis = np.array(task.advance_axis)
    tip = vector(view["vision"]["values"][-1]["tip_m"], (3,))
    offset = tip-task.target_m
    # Distance to the insertion line or the local tangent through the path waypoint.
    lateral = offset-axis*(offset @ axis)
    scores = []
    for check in allowed:
        delta = vector(check.action.delta[:3], (3,))
        advance = delta @ axis
        cross = delta-axis*advance
        # Remove the axial component before summing to keep exact transverse ties.
        progress = float(advance/scale)
        correction = float(np.linalg.norm(cross)/scale)
        residual = float(np.linalg.norm(lateral+cross)/scale)
        if not all(map(isfinite, (progress, correction, residual))):
            raise ValueError("invalid geometry score")
        margin = value = None
        if method != "G":
            scales = abs(vector(Bounds(**limits), (6,)))
            if min(scales) <= 0:
                raise ValueError("invalid load scales")
            margins = vector(check.margins, (6,))
            if min(margins) < 0:
                raise ValueError("negative margin on allowed action")
            margin = float(np.clip(min(margins/scales), 0., 1.))
            value = float(progress+weights[0]*margin-weights[1]*correction)
            if not isfinite(value):
                raise ValueError("invalid analytic score")
        scores.append(Score(check.action.action_id, progress, correction, residual, margin, value))
    scores.sort(key=Score.key)
    return Ranking(method, result, scores[0].action_id, tuple(scores))


def compare(task_id, candidates, view, actions, peg, cfg):
    actions = tuple(actions)
    full = screen(task_id, candidates, view, actions, peg)
    nominal = screen(task_id, candidates, view, actions, peg, omit_geometry_error=True)
    if not {c.action for c in full.allowed} <= {c.action for c in nominal.allowed}:
        raise ValueError("B2 allowed outside B1")
    limits = peg.base["example_limits"] if peg else None
    return tuple(rank(name, result, task_id, view, cfg, limits)
                 for name, result in (("B1", nominal), ("B2", full), ("G", full)))
