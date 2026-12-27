"""All 176 x 42 x 2 budgets x 2 caps. Feasibility by exact polygon clipping."""
from concurrent.futures import ProcessPoolExecutor
from itertools import product

import numpy as np

from .continuous_fusion import (CAP_NORMALS, CAPTURE, TINY, clip, envelope, rigid_constraints,
                               unit, vertices)
from .a5_multipoint import project
from .a5_protocol import (ANGLES, CAPS, GROUPS, LOCAL, RADII, REGIMES, camera, jobs,
                          name, observations, read, save, visual)

STROKE = 8.*unit(64)
PHASES = ("I", "II", "III", "IV", "V")


def gates(fixture, pieces):
    # Eliminate the LP margin at g=0. Use the very same stroke and capture
    # polygons as the action LP. There is no translation sampling.
    if not pieces:
        return [False, False], "empty_joint"
    t, lo, hi, _ = envelope(pieces)
    n, rhs = rigid_constraints(fixture, lo, hi)
    dirs = np.vstack([n, CAP_NORMALS])
    support = (t@dirs.T).max(axis=0)
    growth = .5*(CAPTURE@dirs.T).max(axis=0)
    possible = [False, False]
    reason = "yaw_envelope"
    for b in rhs:
        q = vertices(n, b)
        if not len(q):
            continue
        reason = "translation"
        if len(clip(STROKE, n, b-support[:len(n)]+TINY)):
            return [True, True], "ok"
        if not possible[1]:
            limits = (q@dirs.T).max(axis=0)+growth-support
            possible[1] = bool(len(clip(STROKE, dirs, limits+TINY)))
    return possible, reason


def classify(v, f, joint):
    if not joint:
        return "V"
    if v:
        return "I" if f else "II"
    return "III" if f else "IV"


def scan(task):
    job, state, budgets = task
    sensors = observations(job, state, budgets)
    fixture = sensors[0].fixture
    force = [gates(fixture, project(obs, "force"))[0] for obs in sensors]
    cells = list(product(RADII, ANGLES))
    if job[2]:
        cells.append(REGIMES["R3"][:2])
    rows = []
    for r, a in cells:
        image = camera(job, state["fork"], r, a)
        v = gates(fixture, project(visual(sensors[0], image, r, a), "vision"))[0]
        for obs, f in zip(sensors, force):
            joint, reason = gates(fixture, project(visual(obs, image, r, a)))
            for i, method in enumerate(CAPS):
                rows.append(dict(case=name(job), group=GROUPS[job[0]], radius=r, angle=a,
                                 budget=obs.budget.name, method=method, vision=v[i], force=f[i],
                                 phase=classify(v[i], f[i], joint[i]),
                                 cause="ok" if joint[i] else reason))
    save(LOCAL/"grid"/(name(job)+".json"), rows)


def grid(workers, resume=False):
    states, budgets = [read(LOCAL/(p+".json")) for p in ("states","budgets")]
    (LOCAL/"grid").mkdir(exist_ok=True)
    todo = [(j, states[name(j)], budgets) for j in jobs()
            if not resume or not (LOCAL/"grid"/(name(j)+".json")).exists()]
    with ProcessPoolExecutor(workers) as pool:
        for i, _ in enumerate(pool.map(scan, todo), 1):
            if i%8 == 0 or i==len(todo):
                print("Grid", i, "/", len(todo), flush=True)


if __name__ == "__main__":
    grid(3)
