"""Offline paired A4 / A5 audit. Never pass scoring fields to a decision."""
import pickle

import numpy as np

from . import continuous_fusion as single
from . import a5_multipoint as multi
from .a3_theorem import polygon_distance
from .a4_baselines import modes
from .a4_evidence import write_csv
from .a5_protocol import (GROUPS, LOCAL, OUT, jobs, name, observations, read)


def contains(parts, pose):
    return any(p.lo-1e-8 <= pose[2] <= p.hi+1e-8 and
               polygon_distance(p.polygon, pose[:2]) <= 1e-7 for p in parts)


def why(parts, vision, pose, obs):
    if contains(parts, pose):
        return "kept"
    if not contains(vision, pose):
        prior, lo, hi = single.domain(obs, False)
        if not lo <= pose[2] <= hi or polygon_distance(prior, pose[:2]) > 1e-7:
            return "workspace"
        return "old_vision"
    return "empty_cad" if not parts else "cad_exclusion"


def compare(job, state, obs):
    v = multi.project(obs, "vision")
    va = single.envelope(v)[-1]
    info = state["info"]
    for label, model in (("A4", single), ("A5", multi)):
        # One online call, including projection and any fallback, always at cap=0.
        result = model.decide(obs, 0.)
        parts = model.project(obs)
        q = multi.estimate if label == "A5" else single.inversion
        radii = [q(obs, m)[1] for m in modes(obs)]
        yield dict(case=name(job), group=GROUPS[job[0]], budget=obs.budget.name, model=label,
                   prefix=info["prefix"], source=info["source"], sample=info["sample"], fork=info["fork"],
                   continued_blocks=state["blocks"]-1, fz_N=obs.wrench[2], z_mm=obs.z,
                   min_block_N=min(info["block_fz"]), max_block_N=max(info["block_fz"]),
                   contact_min=state["min_contacts"], contact_max=state["max_contacts"],
                   eps_f=obs.budget.force, eps_tau=obs.budget.torque,
                   error_f=state["error_f"], error_tau=state["error_tau"],
                   rho_mm=max(radii) if radii and None not in radii else None,
                   pitch_deg=state["fork"][3], roll_deg=state["fork"][4],
                   shift_mm=float(np.linalg.norm(np.subtract(state["fork"][:2], state["initial"][:2]))),
                   yaw_shift_deg=state["fork"][2]-state["initial"][2],
                   initial_check=contains(parts, state["initial"]),
                   sample_contains_truth=contains(parts, state["sample"]),
                   frame_contains_truth=contains(parts, state["fork"]),
                   fork_radius_mm=np.linalg.norm(state["fork"][:2]),
                   initial_reason=why(parts, v, state["initial"], obs),
                   frame_reason=why(parts, v, state["fork"], obs),
                   empty_joint=not parts, nonempty_area_ratio=result["area_mm2"]/va if parts else None,
                   ms=result["ms"])


def support(job, state):
    """Offline attribution only. D13 body indices 1/2 are the rim/post."""
    info = state["info"]
    residual = np.subtract(state["fork"][:3], info["camera"])
    diag = dict(old_camera_error_mm=np.linalg.norm(residual[:2]), old_yaw_error_deg=residual[2])
    if job[2]:
        with (LOCAL/(name(job)+".pkl")).open("rb") as f:
            sim = pickle.load(f)
        ticks = range(info["sample"]-98, info["sample"]+1, 2)
        for i, key in ((1, "rim_fz_N"), (2, "post_fz_N")):
            diag[key] = np.mean([sim.history[t][-1].get(i, (0.,)*4)[2] for t in ticks])
    return diag


def audit():
    states, budgets = [read(LOCAL/(p+".json")) for p in ("states","budgets")]
    rows = []
    OUT.mkdir(parents=True, exist_ok=True)
    for job in jobs():
        state = states[name(job)]
        block = [r for obs in observations(job, state, budgets) for r in compare(job, state, obs)]
        diag = support(job, state)
        rows.extend(dict(r, **diag) for r in block)
    write_csv(OUT/"multipoint_audit.csv", rows)
    print("Paired audit", len(rows))


if __name__ == "__main__":
    audit()
