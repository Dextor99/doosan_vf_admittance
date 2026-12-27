"""S1-A5 settings, independent calibration and one common frozen state per prefix."""
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict, replace
import json
import pickle

import numpy as np
from scipy.spatial.transform import Rotation

from assembly_lab.v7_joint import disturbance as d13_noise
from .run_a2 import disturbance as a2_noise
from .a4_probe import forks, metadata, press, sense
from .a4_protocol import (Budget, CONSERVATIVE, LOCAL as ARCHIVE, OUT as OLD_OUT,
                          METHODS, PURE, PRELOAD, jobs, name)

OUT = OLD_OUT.parent/"A5"
LOCAL = ARCHIVE.parent/"A5"
CAL = "calibrated_preload50_budget"
XJC = CONSERVATIVE.name
SEED = 270215
RADII = (.6, 1., 1.5, 2., 2.5, 3., 4.)
ANGLES = (.25, .5, 1., 1.5, 2., 3.)
GROUPS = {-1:"D13", 4:"G2_1.2", 5:"G2_0.6", 8:"G4_1.2", 9:"G4_0.6"}
REGIMES = {"R1": (1.5, .5, (4, 5, 8, 9)), "R2": (2., 1., (-1, 4, 8)), "R3": (3.5, .5, (-1,))}
PRIOR = "M1_prior_clipped"
CONTROLS = (METHODS[0], PRIOR, *METHODS[1:4], PURE)
FUSION = METHODS[4:]
CAPS = dict(zip(FUSION, (0., .5)))


def calibrate(family):
    rng = np.random.default_rng([SEED, int(family == "A2")])
    means = []
    for i, k in enumerate(rng.integers(1600, 5801, 4096)):
        stream = d13_noise(40001+2*i) if family == "D13" else a2_noise(100, i)
        means.append(stream[k-98:k+1:2].mean(axis=0))
    bounds = np.quantile(np.linalg.norm(np.reshape(means, (-1, 2, 3)), axis=2), .995, axis=0)
    return Budget(CAL, *map(float, bounds))


def read(path):
    return json.loads(path.read_text())


def save(path, value):
    tmp = path.with_suffix(".tmp")
    tmp.write_text(json.dumps(value, default=np.generic.item, allow_nan=False))
    tmp.replace(path)


def pose(row):
    angle = Rotation.from_quat([*row[6:9], row[5]]).as_euler("xyz", degrees=True)
    return [*row[2:4], *angle[::-1]]


def freeze(task):
    job, archive = task
    key = name(job)
    seq = forks(job)
    sim, noise, start = next(seq)
    if archive and start != archive[0]:
        raise ValueError(f"A4 prefix mismatch {key}")
    if job[2]:
        window, stop = press(sim, noise)
        blocks = 1
        while stop == "preload_timeout" and blocks < 4:
            window, stop = press(sim, noise)
            blocks += 1
        if stop:
            return key, dict(stop=stop, end=len(sim.history)-1)
        servo = sim.drives[sim.selected]
        pos, orient, _, _ = servo.target(sim.data.time)
        servo.trim[:] = 0.
        servo.path = [(0., pos, orient, np.zeros(3), np.zeros(3), 1.)]
        servo.ends = np.array([1.])
        sim.solve()
        info = metadata(sim, PRELOAD, start["camera"], window, "", start["prefix"])
    else:
        sim, noise, info = next(seq)
        if archive:
            if info != archive[1]:
                raise ValueError(f"A4 preload mismatch {key}")
            info = archive[1]
    k = info["sample"]
    ticks = range(k-98, k+1, 2)
    counts = [sim.history[t][9] for t in ticks]
    err = noise[list(ticks)].mean(axis=0)
    with (LOCAL/(key+".pkl")).open("wb") as f:
        pickle.dump(sim, f, protocol=5)
    return key, dict(info=info, initial=pose(sim.history[0]), sample=pose(sim.history[k]),
                     fork=pose(sim.history[-1]), min_contacts=min(counts), max_contacts=max(counts),
                     error_f=np.linalg.norm(err[:3]), error_tau=np.linalg.norm(err[3:]),
                     reused=bool(archive), blocks=blocks if job[2] else 1)


def prepare(workers):
    LOCAL.mkdir(parents=True, exist_ok=True)
    OUT.mkdir(parents=True, exist_ok=True)
    budgets = {family: asdict(calibrate(family)) for family in ("D13","A2")}
    save(LOCAL/"budgets.json", budgets)
    print(budgets, flush=True)
    old = ARCHIVE/"observations.json"
    archive = read(old)["probes"] if old.exists() else {}
    tasks = [(j, archive.get(name(j))) for j in jobs()]
    with ProcessPoolExecutor(workers) as pool:
        states = dict(pool.map(freeze, tasks))
    save(LOCAL/"states.json", states)
    failed = {k:v for k,v in states.items() if "stop" in v}
    print("Frozen", len(states), "failures", failed, flush=True)
    if failed:
        raise RuntimeError("unavailable preload")


def observations(job, state, budgets):
    cfg = Budget(**budgets["D13" if job[2] else "A2"])
    return [sense(job, state["info"], b) for b in (cfg, CONSERVATIVE)]


def camera(job, fork, radius, angle):
    # The only entry point for truth when generating grid and regime observations.
    j, i, h = job
    rng = np.random.default_rng([SEED, 2, j+1, i, h, round(radius*100), round(angle*100)])
    phi = rng.uniform(0., 2*np.pi)
    delta = np.r_[radius*np.sqrt(rng.random())*np.array([np.cos(phi), np.sin(phi)]),
                  rng.uniform(-angle, angle)]
    return tuple(np.array(fork[:3])+delta)


def visual(obs, measurement, radius, angle):
    return replace(obs, camera=measurement, radius=radius, yaw_error=angle)


if __name__ == "__main__":
    prepare(8)
