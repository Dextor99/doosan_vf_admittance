"""Paired R1-R3 rollouts. Only use pickle files produced locally by a5_protocol."""
from concurrent.futures import ProcessPoolExecutor
import pickle

import numpy as np
from scipy.signal import lfilter

from .a4_baselines import baseline
from .a4_probe import extended_noise
from .a4_rollout import physical
from .run_a2 import disturbance
from .continuous_fusion import phase
from .a5_multipoint import decide
from .a5_protocol import (LOCAL, GROUPS, REGIMES, PRIOR, CONTROLS, CAPS, camera, jobs,
                          name, observations, read, save, visual)


def long_noise(i):
    white = np.random.default_rng(76001+2*i).normal(size=(32000, 6))
    ar = lfilter([np.sqrt(.19)], [1., -.9], white, axis=0)
    noise = (ar+np.arange(len(ar))[:, None]/6000)*[.03, .03, .03, .001, .001, .001]
    np.testing.assert_array_equal(noise[:20000], extended_noise(i))
    return noise


def plans(obs):
    # Rigid minimax center of the clipped prior. Same wall objective as F1.
    prior = decide(obs, 0., "vision")
    for m in CONTROLS:
        if m == PRIOR:
            yield m, dict(action=prior["action"], ms=prior["ms"], decision="execute")
        else:
            yield m, baseline(m, obs)
    for m, cap in CAPS.items():
        v = prior if not cap else decide(obs, cap, "vision")
        f = decide(obs, cap, "force")
        joint = decide(obs, cap)
        joint["gate_reason"] = joint.pop("reason")
        joint.update(phase=phase(v, f, joint), vision_ok=v["decision"]=="execute",
                     force_ok=f["decision"]=="execute", area_ratio=joint["area_mm2"]/v["area_mm2"])
        yield m, joint


def run(task):
    job, state, budgets = task
    j, i, h = job
    key = name(job)
    info = state["info"]
    with (LOCAL/(key+".pkl")).open("rb") as f:
        sim = pickle.load(f)
    noise = long_noise(i) if h else disturbance(j, i)
    obs = observations(job, state, budgets)[0]
    rows, cache = [], {}
    for regime, (r, a, groups) in REGIMES.items():
        if j not in groups:
            continue
        image = camera(job, state["fork"], r, a)
        sensed = visual(obs, image, r, a)
        for m, plan in plans(sensed):
            action = tuple(plan.pop("action"))
            if action not in cache:
                cache[action] = physical(sim, job, noise, info, action)
            rows.append(dict(case=key, group=GROUPS[j], regime=regime, method=m,
                             prefix=info["prefix"], sample=info["sample"], fork=info["fork"],
                             camera_x=image[0], camera_y=image[1], camera_yaw=image[2],
                             dx=action[0], dy=action[1], turn=action[2], **plan, **cache[action]))
    save(LOCAL/"closed"/(key+".json"), rows)
    return key


def closed(workers, resume=False):
    states, budgets = [read(LOCAL/(p+".json")) for p in ("states","budgets")]
    (LOCAL/"closed").mkdir(exist_ok=True)
    todo = [(j, states[name(j)], budgets) for j in jobs()
            if not resume or not (LOCAL/"closed"/(name(j)+".json")).exists()]
    with ProcessPoolExecutor(workers) as pool:
        for i, key in enumerate(pool.map(run, todo), 1):
            if i%8 == 0 or i==len(todo):
                print("Closed", i, "/", len(todo), key, flush=True)


if __name__ == "__main__":
    closed(8)
