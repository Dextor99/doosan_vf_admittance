"""Observation-only A4 baselines. The arrow is confined to these controls."""
from time import perf_counter_ns

import numpy as np
from .a2_control import vision_action
from .a3_theorem import bands
from .a4_protocol import METHODS, PURE


def modes(obs):
    # ±0.5 mm encoder interval. Allow side support below the top.
    low, high = obs.z-.5, obs.z+.5
    active = []
    if obs.post_height is not None and high >= obs.post_height and low <= obs.post_height+21.:
        active.append("post")
    if obs.fixture.outer is not None and high >= 20. and low <= 41.:
        active.append("rim")
    return tuple(active)


def inversion(obs, mode):
    w, budget = obs.wrench, obs.budget
    if w[2] <= budget.force:
        return None, None
    band = bands(obs.fixture)[mode]
    # Relative lower face of the driven part, as in A3. Deep side support
    # widens the height interval, including encoder and tilt uncertainty.
    height = obs.post_height if mode == "post" else 20.
    tilt = np.arccos(np.cos(np.deg2rad(.5))**2)
    dz = max(band.hi*np.sin(tilt), height-obs.z+20.+.5)
    rho = (1000*budget.torque+(20+band.hi)*budget.force
           + dz*(np.hypot(*w[:2])+budget.force))/w[2]
    return (1000*np.array([-w[4], w[3]])-20*np.array(w[:2]))/w[2], float(rho)


def arrow(obs):
    w = obs.wrench
    active = modes(obs)
    if not active or w[2] <= .35:
        return np.zeros(2), 0.
    # Height-only heuristic for comparison, including same-height D13 ambiguity.
    post = "post" in active and ("rim" not in active or obs.z >= 20+(obs.post_height+20)/2)
    z = (obs.post_height if post else 20.)-obs.z
    xy = (1000*np.array([-w[4], w[3]])+z*np.array(w[:2]))/w[2]
    if np.linalg.norm(xy) < 1.:
        return np.zeros(2), 0.
    rho = max(inversion(obs, m)[1] for m in active)
    return (3.75 if post else -3.75)*xy/np.linalg.norm(xy), obs.radius/(obs.radius+rho)


def baseline(method, obs):
    start = perf_counter_ns()
    if method == PURE:
        action = np.r_[arrow(obs)[0], 0.]
    else:
        action = vision_action(obs.camera)
        if method != METHODS[0]:
            xy, conf = arrow(obs)
            weight = {METHODS[1]: 1., METHODS[2]: .5, METHODS[3]: conf}[method]
            action[:2] = (1-weight)*action[:2]+weight*xy
    return dict(action=action.tolist(), ms=(perf_counter_ns()-start)*1e-6, decision="execute")
