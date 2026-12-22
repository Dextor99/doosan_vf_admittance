"""Peg action support only. No calibration or action authority."""
from typing import NamedTuple

import numpy as np

from .load_model import vector


class Support(NamedTuple):
    in_domain: bool
    source_action: str
    reason: str


def basic(step_m):
    if not np.isfinite(step_m) or step_m <= 0:
        raise ValueError("invalid step")
    actions = {"zero": (0., 0., 0.)}
    for i, axis in enumerate("xyz"):
        for sign, k in (("+", 1), ("-", -1)):
            delta = [0., 0., 0.]
            delta[i] = k*step_m
            actions[sign+axis] = tuple(delta)
    return actions


def menu(cfg):
    c = cfg["clearance_m"]
    lateral = basic(c*cfg["correction_ratio"])
    actions = {}
    for i, ratio in enumerate(cfg["advance_ratios"], 1):
        for name in ("zero", "+x", "-x", "+y", "-y"):
            actions[f"advance_{i}_{name}"] = (*lateral[name][:2], ratio*c)
    actions["retreat"] = (0., 0., -cfg["retreat_ratio"]*c)
    if (len(set(actions.values())) != 11 or not np.isfinite(list(actions.values())).all()
            or c <= 0 or cfg["retreat_ratio"] <= 0 or min(cfg["advance_ratios"]) <= 0):
        raise ValueError("invalid menu")
    return actions


def support(scope, modes, delta_m):
    """Match whole actions in every plausible mode, ignoring only roundoff in metres."""
    d = vector(delta_m, (3,))
    possible = set(modes)
    if not possible or not possible <= set(scope["modes"]):
        return Support(False, "", "unsupported_mode")
    for name, expected in basic(scope["step_m"]).items():
        if name in scope["actions"] and np.allclose(d, expected, atol=1e-15, rtol=0):
            return Support(True, name, "basic_action")
    return Support(False, "", "combination" if np.count_nonzero(d) > 1 else "unsupported_step")
