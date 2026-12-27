"""Time complete observation-only decisions before scoring or simulating branches."""
import json

import numpy as np

from .a4_baselines import baseline, inversion, modes
from .a4_probe import sense
from .a4_protocol import Budget, CAP, LOCAL, METHODS, PURE, SENS, jobs, name
from .continuous_fusion import decide, phase


def proposals(obs):
    radii = [inversion(obs, m)[1] for m in modes(obs)]
    rho = max(radii) if radii and None not in radii else None
    plans = {}
    cases = [(METHODS[4], 0.), (METHODS[5], CAP)]
    if obs.post_height is None:
        cases.append((SENS, 1.))
    for method, cap in cases:
        joint = decide(obs, cap)
        visual = decide(obs, cap, "vision")
        force = decide(obs, cap, "force")
        joint.update(phase=phase(visual, force, joint), vision_feasible=visual["decision"] == "execute",
                     force_feasible=force["decision"] == "execute", visual_area_mm2=visual["area_mm2"],
                     area_ratio=joint["area_mm2"]/visual["area_mm2"], rho_mm=rho,
                     height_modes="+".join(modes(obs)), force_area_mm2=force["area_mm2"],
                     vision_margin_mm=visual["margin_mm"], force_margin_mm=force["margin_mm"])
        plans[method] = joint
    return plans


def observations():
    data = json.loads((LOCAL/"observations.json").read_text())
    budgets = [Budget(**b) for b in data["budgets"]]
    for job in jobs():
        for info in data["probes"][name(job)]:
            for b in (budgets if job[2] else budgets[1:]):
                key = f"{name(job)}/{info['stage']}/{b.name}"
                yield key, job, info, sense(job, info, b)


def plan():
    plans = {}
    for i, (key, _, _, obs) in enumerate(observations(), 1):
        plans[key] = proposals(obs)
        if i % 32 == 0:
            print(f"Decisions {i}/352", flush=True)
    (LOCAL/"plans.json").write_text(json.dumps(plans, allow_nan=False))


def benchmark():
    """Sequential timing pass. Reject any change of the executed actions or gates."""
    plans = json.loads((LOCAL/"plans.json").read_text())
    out = {}
    for key, job, _, obs in observations():
        if name(job) not in out:
            out[name(job)] = json.loads((LOCAL/"base"/(name(job)+".json")).read_text())
        controls = {r["method"]: r for r in out[name(job)] if r["key"] == key}
        for m in (*METHODS[:4], PURE):
            measured = baseline(m, obs)
            np.testing.assert_array_equal(measured["action"], controls[m]["action"])
            controls[m]["ms"] = measured["ms"]
        for m, old in plans[key].items():
            measured = decide(obs, old["cap_mm"])
            np.testing.assert_allclose(measured["action"], old["action"], atol=1e-8, rtol=0)
            if measured["decision"] != old["decision"]:
                raise ValueError("decision changed in timing pass")
            old["ms"] = measured["ms"]
    times = {k: {m: r["ms"] for m, r in v.items()} for k, v in plans.items()}
    for cases in out.values():
        for r in cases:
            times[r["key"]][r["method"]] = r["ms"]
    (LOCAL/"timings.json").write_text(json.dumps(times, allow_nan=False))
