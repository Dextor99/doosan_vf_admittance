"""Offline T26. A screened choice is an ID only, never an actuator command."""
from dataclasses import dataclass
from math import acos, isfinite, pi

import numpy as np

from tasks.interfaces import Candidate
from tasks.local import validate_v1
from tasks.task import describe
from .action_domain import menu, support
from .envelope import Bounds, Envelope, Uncertainty, peg_predictions
from .load_model import classify, features, vector


@dataclass(frozen=True)
class PegModel:
    scope: dict
    model: dict
    radii: dict
    base: dict
    peak: dict
    mode_limits: dict


@dataclass(frozen=True)
class Check:
    action: Candidate
    reasons: tuple
    margins: tuple = ()  # minimum across modes and horizons, in Bounds order

    @property
    def allowed(self):
        return not self.reasons


@dataclass(frozen=True)
class Screen:
    modes: tuple
    checks: tuple

    @property
    def allowed(self):
        return tuple(c for c in self.checks if c.allowed)


@dataclass(frozen=True)
class Choice:
    status: str
    action_id: str | None
    scores: tuple = ()


def unique(actions):
    """Resolve exact V1 aliases by smallest ID. A reused ID cannot change its delta."""
    ids, deltas = {}, {}
    for a in sorted(actions, key=lambda x: x.action_id):
        if not a.action_id or ids.setdefault(a.action_id, a.delta) != a.delta:
            raise ValueError("ambiguous action ID")
        deltas.setdefault(a.delta, a)
    return tuple(deltas.values())


def propose(task_id, cfg):
    task = describe(task_id)
    spec = cfg[task_id]
    if task_id == "peg":
        moves = menu(spec)
    else:
        if any(not isfinite(x) or x <= 0 for x in spec.values()):
            raise ValueError("invalid task scale")
        if task_id == "surface":
            d = spec["adjust_m"]
            moves = {"normal_in": (0., 0., d), "normal_out": (0., 0., -d)}
            for speed in ("slow", "regular"):
                x = spec[speed+"_m"]
                moves[speed] = (x, 0., 0.)
                for sign, y in (("+", d), ("-", -d)):
                    moves[speed+"_"+sign+"y"] = (x, y, 0.)
                    moves[speed+"_"+sign+"z"] = (x, 0., y)
        else:
            d, z = spec["correct_m"], spec["advance_m"]
            moves = {"advance": (0., 0., z), "retreat": (0., 0., -z)}
            for sign, x in (("+", d), ("-", -d)):
                moves["advance_"+sign+"x"] = (x, 0., z)
                moves["advance_"+sign+"y"] = (0., x, z)
    actions = []
    for name, xyz in moves.items():
        delta = xyz+(0.,)*3
        validate_v1(task, delta)
        actions.append(Candidate(name, delta))
    return unique(actions)


def peak_margins(peg, view, modes, delta, uncertainty):
    limits = Bounds(**peg.base["example_limits"])
    predictions = peg_predictions(peg.model, peg.radii, modes, view, delta)
    rows = Envelope(predictions, modes, uncertainty, limits).check(1.).rows
    margins = []
    for row in rows:
        extra = vector([peg.peak[row.mode][k]["radius"] for k in Bounds._fields], (6,))
        if min(extra) < 0:
            raise ValueError("negative peak margin")
        # Expand lower bounds down and upper bounds up, matching T24a M1.
        expanded = Bounds(*(np.array(row.bounds)+extra*[-1, 1, 1, -1, 1, 1]))
        margins.append(list(expanded.margins(limits).values()))
    return tuple(vector(np.min(margins, axis=0), (6,)).tolist())


def screen(task_id, cfg, view, actions, peg=None, *, omit_geometry_error=False):
    """Only T21 projected views enter this function. Recheck the whole frozen menu."""
    actions = unique(actions)
    if actions != propose(task_id, cfg) or cfg["action_release"] is not False:
        raise ValueError("unexpected menu or release setting")

    def reject(reason, modes=()):
        return Screen(modes, tuple(Check(a, (reason,)) for a in actions))

    if view is None:
        return reject("invalid_observation")
    if task_id != "peg" or peg is None or peg.scope.get("action_release") is not False:
        return reject("invalid_model")
    try:
        features(view, (0.,)*3, "force")
        ref = vector(view["pose"]["values"][-1]["reference_m"], (3,))
        modes = tuple(classify(view, peg.mode_limits)[0])
    except (KeyError, ValueError, IndexError, TypeError):
        return reject("invalid_observation")
    try:
        v = view["vision"]["values"][-1]
        axis = vector(v["axis"], (3,))
        width = vector(v["half_width_m"], (3,))
        angle = v["half_angle_rad"]
        if (abs(np.linalg.norm(axis)-1) > 1e-9 or min(width) < 0 or not 0 <= angle
                or acos(np.clip(axis[2], -1, 1))+angle+peg.base["fixed_angle_rad"] >= pi/2):
            return reject("invalid_geometry", modes)
        uncertainty = Uncertainty(axis, width, peg.base["fixed_angle_rad"], angle)
        # B1 retains the observed axis and all validity checks, removing only propagation.
        if omit_geometry_error:
            uncertainty = Uncertainty(axis, (0.,)*3, 0., 0.)
    except (KeyError, ValueError, IndexError, TypeError):
        return reject("invalid_geometry", modes)

    box = vector(cfg["peg"]["reference_box_m"], (3,))
    checks = []
    for a in actions:
        delta = a.delta[:3]
        match = support(peg.scope, modes, delta)
        reasons = []
        if np.any(np.maximum(abs(ref), abs(ref+delta)) > box):
            reasons.append("unreachable")
        if not match.in_domain:
            reasons.append(match.reason)
        margins = ()
        if not reasons:
            try:
                margins = peak_margins(peg, view, modes, delta, uncertainty)
            except (ValueError, KeyError, TypeError, FloatingPointError, OverflowError):
                return reject("invalid_model", modes)
            reasons.extend(k for k, m in zip(Bounds._fields, margins) if m < 0)
        checks.append(Check(a, tuple(reasons), margins))
    return Screen(modes, tuple(checks))


def choose(result, score):
    allowed = result.allowed
    if not allowed:
        return Choice("empty", None)
    if len(allowed) == 1:
        return Choice("single", allowed[0].action.action_id)
    scores = tuple(sorted((c.action.action_id, float(score(c))) for c in allowed))
    if not all(isfinite(x) for _, x in scores):
        raise ValueError("nonfinite score")
    return Choice("ranked", min(scores, key=lambda pair: (-pair[1], pair[0]))[0], scores)
