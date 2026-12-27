"""A4 common forks and archived observations, without post-fork measurements."""
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict
from functools import lru_cache
from hashlib import sha256
import json

import numpy as np
from scipy.signal import lfilter

from assembly_lab.physics import Simulation
from assembly_lab.v7_contact import probe as d13_probe, step, CYCLE
from assembly_lab.v7_height import scene, inputs
from assembly_lab.v7_joint import disturbance as old_noise
from experiments.v70_boundary import trace
from experiments.v70_ablation import OUT as ARCHIVE
from .a2_control import Observation, arrived, probe
from .a2_geometry import FIXTURES, design
from .a3_archives import records
from .a4_protocol import (D13, LOCAL, LIGHT, OLD, PRELOAD, SensorInput, CONSERVATIVE,
                          calibrate, jobs, name)
from .run_a2 import OUT as A2, cohort, disturbance

TARGET = 3.5
MAX_CYCLES = 180


def digest(raw):
    return sha256(raw.tobytes()).hexdigest()


@lru_cache(maxsize=1)
def original():
    hashes = {(int(r["parent"]), int(r["height"])): r["prefix"]
              for r in records(ARCHIVE/"results.csv") if r["mask"] == "no_frame"}
    hashes.update({r["case"]: r["prefix_sha256"] for r in records(A2/"summary.csv")
                   if r["arm"] == "main_3ms"})
    return hashes


def extended_noise(parent):
    # Continue the same AR(1) stream past the old 9000-step archive length.
    rng = np.random.default_rng(76001+2*parent)
    white = rng.normal(size=(20000, 6))
    ar = lfilter([np.sqrt(.19)], [1., -.9], white, axis=0)
    noise = (ar+np.arange(len(ar))[:, None]/6000)*[.03, .03, .03, .001, .001, .001]
    np.testing.assert_array_equal(noise[:9000], old_noise(2*parent+1))
    return noise


def press(sim, noise):
    """10 ms delayed block feedback, 3 mm/s limit, 50 ms continuously in band."""
    servo = sim.drives[sim.selected]
    stable = []
    for _ in range(MAX_CYCLES):
        block = arrived(sim, noise)
        fz = float(np.mean([x.wrench[2] for x in block]))
        # Move the reference incrementally, never use actual contact identity.
        servo.trim[2] -= .001*np.clip(.012*(TARGET-fz), -.03, .03)
        sim.solve()
        if step(sim, CYCLE):
            return [], "probe_load"
        block = arrived(sim, noise)
        fz = np.mean([x.wrench[2] for x in block])
        if 3. <= fz <= 4.5 and (stable or fz >= 3.4):
            stable.append(block)
            if len(stable) == 5:
                return [x for b in stable for x in b], ""
        else:
            stable.clear()
    return [], "preload_timeout"


def metadata(sim, stage, camera, window, stop, source):
    raw = trace(sim)
    joint = np.array([[x.height, *x.wrench] for x in window]) if window else None
    return dict(stage=stage, camera=list(map(float, camera)), prefix=digest(raw), source=source,
                fork=len(raw)-1, stop=stop, sample=window[-1].sample if window else None,
                samples=len(window), z=float(joint[:, 0].mean()) if window else None,
                wrench=joint[:, 1:].mean(axis=0).tolist() if window else None,
                block_fz=[float(x.mean()) for x in joint[:, 3].reshape(5, 10)] if
                window and stage == PRELOAD else [], peak=sim.peak,
                moment=float(np.linalg.norm(raw[:, 11:14], axis=1).max()))


def forks(job):
    j, i, h = job
    if h:
        with np.load(ARCHIVE/f"p{i}_h{h}.npz", allow_pickle=False) as data:
            prefix = data["prefix"]
        source = digest(prefix)
        if source != original()[i, h]:
            raise ValueError("D13 source changed")
        noise = extended_noise(i)
        sim = Simulation(scene(i, h, "H20 分段" if h == 20 else "原轨迹"))
        if d13_probe(sim, noise):
            raise ValueError("unexpected D13 probe stop")
        np.testing.assert_array_equal(trace(sim), prefix)
        end = len(prefix)-1
        ticks = end+np.arange(-82, 0, 20)
        # Never construct the fresh camera. Measurements come from the archive.
        window = [Observation(int(t), prefix[t, 3], tuple(prefix[t, 8:14]+noise[t])) for t in ticks]
        yield sim, noise, metadata(sim, OLD, inputs(i)[1], window, "", source)
        return
    pose, camera = cohort(j)
    noise = disturbance(j, i)
    sim = Simulation(design(FIXTURES[j], pose[i]))
    signal, stop = probe(sim, noise)
    raw = trace(sim)
    source = digest(raw)
    if not signal or stop or source != original()[name(job)]:
        raise ValueError(f"A2 light probe mismatch {name(job)}")
    # Same light signal as A2: median of the initial sustained trigger hits.
    info = metadata(sim, LIGHT, camera[i], [signal], stop, source)
    end = len(raw)-101
    ticks = np.arange(end-20, end, 2)
    info["samples"] = int(np.count_nonzero(raw[ticks, 10]+noise[ticks, 2] > .35))
    yield sim, noise, info
    window, stop = press(sim, noise)
    # Transfer the z trim into the programmed reference exactly once before follow().
    servo = sim.drives[sim.selected]
    pos, orient, _, _ = servo.target(sim.data.time)
    servo.trim[:] = 0.
    servo.path = [(0., pos, orient, np.zeros(3), np.zeros(3), 1.)]
    servo.ends = np.array([1.])
    sim.solve()
    yield sim, noise, metadata(sim, PRELOAD, camera[i], window, stop, source)


def sense(job, info, budget):
    j, _, h = job
    if info["stop"] or info["sample"] > info["fork"]-2:
        raise ValueError("stopped or not arrived")
    return SensorInput(D13 if h else FIXTURES[j], h or None, tuple(info["camera"]),
                       5. if h else 4., 3., info["z"], tuple(info["wrench"]), budget)


def collect(job):
    return name(job), [entry for _, _, entry in forks(job)]


def prepare(workers):
    LOCAL.mkdir(parents=True, exist_ok=True)
    budget = calibrate()
    print("Independent budget", budget, flush=True)
    original()
    with ProcessPoolExecutor(workers) as pool:
        probes = dict(pool.map(collect, jobs()))
    data = dict(budgets=[asdict(budget), asdict(CONSERVATIVE)], probes=probes)
    (LOCAL/"observations.json").write_text(json.dumps(data, allow_nan=False))
    print(f"Verified {len(probes)} original probes", flush=True)
