"""Shared-prefix A4 closed loops and independent geometric scores."""
from concurrent.futures import ProcessPoolExecutor
from copy import deepcopy
import json

import numpy as np
from scipy.spatial.transform import Rotation

from assembly_lab.v7_contact import WINDOW
from experiments.v70_boundary import trace
from .a2_control import follow
from .a2_geometry import FIXTURES, endpoints, score, solids
from .a4_baselines import baseline
from .a4_probe import digest, forks, original, sense
from .a4_protocol import (Budget, D13, LOCAL, METHODS, PURE, jobs, name)


def evaluate(branch, job, stop):
    j, _, h = job
    f = D13 if h else FIXTURES[j]
    result = score(branch, f, stop)
    if h and h != 30:
        # A2's post mesh is 30 mm. Rebuild only the height-dependent part for D13.
        _, bore, pillar = solids(f)
        pillar = pillar.copy()
        pillar[pillar[:, 2] > 0, 2] += h-30.
        end = result["release_step"] or result["steps"]
        window = list(branch.history)[max(0, end-WINDOW+1):]
        xyz = np.array([r[2:5] for r in window])
        rot = Rotation.from_quat([[*r[6:9], r[5]] for r in window]).as_matrix()
        gap = np.inf
        for start in range(0, len(rot), 32):
            sl = slice(start, start+32)
            local = (pillar-xyz[sl, None, :])@rot[sl]
            gap = min(gap, -(local[:, :, :2]@bore[:, :2].T+bore[:, 2]).max())
        result["min_post_margin_mm"] = float(gap)
        result.update(endpoints(result))
        if result["physically_seated"]:
            result["reason"] = "+".join(label for label, margin in (
                ("rim", result["min_outer_margin_mm"]), ("post", gap)) if margin < .1) or "ok"
    return result


def physical(sim, job, noise, info, action):
    if np.linalg.norm(action[:2]) > 8.+1e-7 or abs(action[2]) > 10.+1e-8:
        raise ValueError("action exceeds budget")
    branch = deepcopy(sim)
    stop = follow(branch, np.asarray(action), noise, "slow", True)
    raw = trace(branch)
    if digest(raw[:info["fork"]+1]) != info["prefix"]:
        raise ValueError("unequal branch prefix")
    result = evaluate(branch, job, stop)
    result.update(trajectory_sha256=digest(raw), assembly_ms=result["steps"]*.5)
    return result


def rollout(task):
    job, probes, budgets, plans, tag = task
    case = name(job)
    ledger = []
    for sim, noise, info in forks(job):
        stage = info["stage"]
        expected = next(p for p in probes if p["stage"] == stage)
        if info != expected:
            raise ValueError(f"probe mismatch {case}")
        if info["stop"]:
            raise ValueError(f"shared stop requires separate accounting: {case}")
        cache = {}
        for budget in (budgets if job[2] else budgets[1:]):
            obs = sense(job, info, budget)
            key = f"{case}/{stage}/{budget.name}"
            if tag == "base":
                proposals = {m: baseline(m, obs) for m in (*METHODS[:4], PURE)}
            else:
                proposals = plans[key]
            for method, plan in proposals.items():
                action = tuple(plan["action"])
                if action not in cache:
                    cache[action] = physical(sim, job, noise, info, action)
                if "reason" in plan:
                    plan["gate_reason"] = plan.pop("reason")
                ledger.append(dict(key=key, method=method, **plan, **cache[action]))
    target = LOCAL/tag/(case+".json")
    temp = target.with_suffix(".tmp")
    temp.write_text(json.dumps(ledger, allow_nan=False, default=np.generic.item))
    temp.replace(target)
    return len(ledger)


def run(workers, tag, resume=False):
    data = json.loads((LOCAL/"observations.json").read_text())
    budgets = [Budget(**d) for d in data["budgets"]]
    original()
    (LOCAL/tag).mkdir(exist_ok=True)
    plans = {} if tag == "base" else json.loads((LOCAL/"plans.json").read_text())
    tasks = [(job, data["probes"][name(job)], budgets,
              {k: v for k, v in plans.items() if k.startswith(name(job)+"/")}, tag)
             for job in jobs() if not (resume and (LOCAL/tag/(name(job)+".json")).is_file())]
    with ProcessPoolExecutor(workers) as pool:
        for i, _ in enumerate(pool.map(rollout, tasks), 1):
            if i % 8 == 0 or i == len(tasks):
                print(f"{tag}: {i}/{len(tasks)} prefixes", flush=True)
