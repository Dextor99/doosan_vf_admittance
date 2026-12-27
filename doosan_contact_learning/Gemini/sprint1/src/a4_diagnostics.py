"""Optional truth channels computed only after joint plans have been frozen."""
from concurrent.futures import ProcessPoolExecutor
import json

import numpy as np
from scipy.spatial.transform import Rotation

from .a3_theorem import polygon_distance
from .a4_probe import forks, sense
from .a4_protocol import Budget, LOCAL, OLD, PRELOAD, jobs, name
from .continuous_fusion import project


def check(job, data):
    if not (LOCAL/"plans.json").is_file():
        raise ValueError("freeze decisions before scoring")
    results = {}
    for sim, noise, info in forks(job):
        stage = info["stage"]
        expected = next(p for p in data["probes"][name(job)] if p["stage"] == stage)
        if expected != info:
            raise ValueError("diagnostic probe mismatch")
        k = info["sample"]
        if stage == OLD:
            ticks = np.arange(k-80, k+1, 20)
        elif stage == PRELOAD:
            ticks = np.arange(k-98, k+1, 2)
        else:
            ticks = np.arange(info["fork"]-120, info["fork"]-100, 2)
            ticks = [t for t in ticks if sim.history[t][12]+noise[t, 2] > .35]
        if len(ticks) != info["samples"]:
            raise ValueError("window mismatch")
        # History count includes solver-active contacts, not necessarily positive loads.
        counts = [sim.history[t][9] for t in ticks]
        pose = np.array([sim.history[t][2:9] for t in (0, k)])
        yaw = Rotation.from_quat(pose[:, [4, 5, 6, 3]]).as_euler("xyz", degrees=True)[:, 2]
        for config in (data["budgets"] if job[2] else data["budgets"][1:]):
            obs = sense(job, info, Budget(**config))
            pieces = project(obs)
            def contains(index):
                return any(p.lo-1e-8 <= yaw[index] <= p.hi+1e-8
                           and polygon_distance(p.polygon, pose[index, :2]) <= 1e-7 for p in pieces)
            key = f"{name(job)}/{stage}/{obs.budget.name}"
            results[key] = dict(frame_contains_truth=contains(1), initial_check=contains(0),
                                contact_min=int(min(counts)), contact_max=int(max(counts)),
                                contact_last=int(counts[-1]),
                                xy_shift_mm=float(np.linalg.norm(pose[1, :2]-pose[0, :2])),
                                yaw_shift_deg=float(yaw[1]-yaw[0]))
    return results


def diagnose(workers):
    data = json.loads((LOCAL/"observations.json").read_text())
    scores = {}
    seq = list(jobs())
    with ProcessPoolExecutor(workers) as pool:
        for block in pool.map(check, seq, [data]*len(seq)):
            scores.update(block)
    (LOCAL/"diagnostics.json").write_text(json.dumps(scores, allow_nan=False))
