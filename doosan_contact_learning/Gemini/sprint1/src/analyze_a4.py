"""Publish compact evidence, retaining every refusal in each paired denominator."""
from collections import Counter
from hashlib import sha256
import json
import platform

import mujoco
import numpy as np
import scipy

from .a4_evidence import assemble, audit, group, load, write_csv
from .a4_protocol import ENDPOINTS, METHODS, OUT, PURE, SENS, SEED
from .analyze_a2 import fourfold

PHASES = ("I", "II", "III", "IV", "V")
CONVEX = (*METHODS[4:], SENS)
COHORTS = ("D13_cal", "D13_xjc", "G2_light", "G2_preload", "G4_light", "G4_preload")


def describe(xs):
    values = [x for x in xs if x is not None]
    if not values:
        return {}
    return dict(zip(("p50", "p95", "p99", "max"), np.percentile(values, (50, 95, 99, 100)).tolist()))


def timings(rows):
    by_method = {}
    for (method,), cell in group(rows, "method").items():
        by_method[method] = {"all": describe([r["ms"] for r in cell])}
        for (cohort,), sub in group(cell, "cohort").items():
            by_method[method][cohort] = dict(n=len(sub), **describe([r["ms"] for r in sub]))
    return dict(unit="ms", clock="perf_counter_ns", statistic="one serial decision per observed window",
                includes="mode filtering, CAD projection, continuous yaw support, LP and tie-break",
                excludes="probe, counterfactual phase masks, rollout and offline scoring",
                methods=by_method)


def scores(s, prefix=""):
    return [sum(r[prefix+k] for r in s) for k in ENDPOINTS]


def summary(s):
    issued = [r for r in s if r["decision"] == "execute"]
    rejected = [r for r in s if r["decision"] != "execute"]
    return dict(n=len(s), issued=len(issued), strict=scores(s, "strict_"),
                with_fallback=scores(s), fallback_only=scores(rejected), abstained=len(rejected),
                false_release_n=[len(issued)-v for v in scores(issued)],
                false_release_rate=[1-v/len(issued) for v in scores(issued)] if issued else None,
                conservative_exit_rate=[v/len(rejected) for v in scores(rejected)] if rejected else None,
                phases={p: sum(r["phase"] == p for r in s) for p in PHASES} if s[0]["phase"] else None,
                gate_reasons=dict(Counter(r["gate_reason"] for r in s if r["gate_reason"])),
                rollout_reasons=dict(Counter(r["reason"] for r in s)),
                **{k: describe([r[k] for r in s]) for k in
                   ("peak_force_N", "peak_moment_Nm", "assembly_ms", "margin_mm")})


def compression(s):
    valid = [r for r in s if r["gate_reason"] != "empty_joint"]
    return dict(n=len(s), nonempty=len(valid), prior_only=sum(r["rho_mm"] is None for r in s),
                conflict_witnesses={str(cap): sum(r["witness_excess_mm"] is not None and
                                    r["witness_excess_mm"] > 2*cap+1e-6 for r in s)
                                    for cap in (0., .5, 1.)} if not s[0]["height"] else None,
                frame_retained=sum(r["frame_contains_truth"] for r in s),
                xy_shift_mm=describe([r["xy_shift_mm"] for r in s]),
                yaw_shift_deg=describe([abs(r["yaw_shift_deg"]) for r in s]),
                multi_active=sum(r["contact_max"] > 1 for r in s),
                truth_retained=sum(r["joint_contains_truth"] for r in s),
                all_mean_area_ratio=np.mean([r["area_ratio"] for r in s]),
                nonempty_mean_area_ratio=np.mean([r["area_ratio"] for r in valid]) if valid else None,
                compatible=dict(Counter(r["compatible"] for r in s)),
                height_modes=dict(Counter(r["height_modes"] for r in s)),
                yaw_ok_nonempty=sum(r["yaw_ok"] for r in valid),
                probe_fz_N=describe([r["probe_fz_N"] for r in s]),
                rho_mm=describe([r["rho_mm"] for r in s]),
                visual_area_mm2=describe([r["visual_area_mm2"] for r in s]),
                joint_area_mm2=describe([r["area_mm2"] for r in valid]))


def pairs(rows):
    out = []
    for (cohort,), s in group(rows, "cohort").items():
        methods = group(s, "method")
        for right in CONVEX:
            if (right,) not in methods:
                continue
            for left in (*METHODS[:4], PURE, METHODS[4]):
                if left == right:
                    continue
                refs = {r["case"]: r for r in methods[left,]}
                for kind, pre in (("strict", "strict_"), ("with_fallback", "")):
                    for subset in ("all", "IV"):
                        arm = [r for r in methods[right,] if subset == "all" or r["phase"] == "IV"]
                        for endpoint in ENDPOINTS:
                            k = pre+endpoint
                            a, b = [refs[r["case"]][k] for r in arm], [r[k] for r in arm]
                            result = fourfold(a, b) if arm else dict(n=0)
                            out.append(dict(cohort=cohort, left=left, right=right, policy=kind,
                                            phase=subset, endpoint=endpoint, **result,
                                            net_rescue_rate=(sum(b)-sum(a))/len(arm) if arm else None))
    return out


def paired_change(a, b):
    left = {r["case"]: r for r in a}
    if left.keys() != {r["case"] for r in b}:
        raise ValueError("nonmatched cohorts")
    return {k: fourfold([left[r["case"]][k] for r in b], [r[k] for r in b]) for k in ENDPOINTS}


def metrics(rows):
    cohorts, changes = {}, {}
    for (cohort,), s in group(rows, "cohort").items():
        methods = group(s, "method")
        f1 = methods[METHODS[4],]
        subsets = group(f1, "height" if cohort.startswith("D13") else "c_out_mm")
        cohorts[cohort] = dict(methods={m: summary(t) for (m,), t in methods.items()},
                               compression=compression(f1),
                               strata={str(k): compression(t) for (k,), t in subsets.items()})
    lookup = group(rows, "cohort", "method")
    for a, b in zip(COHORTS[::2], COHORTS[1::2]):
        changes[a+"_to_"+b] = {m: paired_change(lookup[a, m], lookup[b, m])
                                for m in (*METHODS, PURE, SENS) if (a, m) in lookup}
    return dict(environment=dict(python=platform.python_version(), numpy=np.__version__,
                                 scipy=scipy.__version__, mujoco=mujoco.__version__),
                endpoint_order=ENDPOINTS, records=len(rows), sets=len(group(rows, "key")),
                source_prefixes=len(group(rows, "source")), forks=len(group(rows, "prefix")),
                unique_trajectories=len(group(rows, "trajectory_sha256")),
                budget_calibration=dict(seed=SEED, streams=4096, percentile=99.5, frames=5,
                                        budgets={b: [s[0]["eps_f_N"], s[0]["eps_tau_Nm"]]
                                                 for (b,), s in group(rows, "budget").items()}),
                summary_sha256=sha256((OUT/"summary.csv").read_bytes()).hexdigest(),
                cohorts=cohorts, rollout_changes=changes)


def analyze():
    rows = load()
    audit(rows)
    write_csv(OUT/"pairs.csv", pairs(rows))
    for path, content in (("metrics.json", metrics(rows)), ("timing.json", timings(rows))):
        (OUT/path).write_text(json.dumps(content, indent=2, allow_nan=False)+"\n", encoding="utf-8")
    from .a4_figure import plot
    plot(rows, OUT/"figures")
    print(f"Validated {len(rows)} decisions, {len(group(rows, 'key'))} paired cohorts, "
          f"{len(group(rows, 'prefix'))} shared forks, strict gates and fallback scores.")


def publish():
    assemble()
    analyze()


if __name__ == "__main__":
    analyze()
