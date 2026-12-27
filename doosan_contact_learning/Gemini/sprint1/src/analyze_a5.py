"""Public A5 tables. Rebuild from the three posted CSV ledgers, without dynamics."""
from collections import Counter
import json
from hashlib import sha256
import platform

import mujoco
import numpy as np
import scipy

from .a4_evidence import group, write_csv
from .a4_protocol import ENDPOINTS
from .a5_evidence import distribution, load, validate
from .a5_protocol import CAL, XJC, CONTROLS, FUSION, OUT, SEED
from .analyze_a2 import fourfold
from .analyze_a4 import describe


def endpoints(rows, pre=""):
    return [sum(r[pre+k] for r in rows) for k in ENDPOINTS]


def rates(values, n):
    return [v/n for v in values] if n else None


def stats(rows):
    issued = [r for r in rows if r["decision"]=="execute"]
    exits = [r for r in rows if r["decision"]!="execute"]
    errors = [len(issued)-s for s in endpoints(issued)]
    return dict(n=len(rows), issued=len(issued), release_rate=len(issued)/len(rows),
                strict=endpoints(issued), with_fallback=endpoints(rows), fallback_only=endpoints(exits),
                error_counts=errors, conditional_errors=rates(errors,len(issued)),
                strict_load=sum(r["stop"]=="load" for r in issued),
                fallback_load=sum(r["stop"]=="load" for r in exits),
                peak_force_N=describe([r["peak_force_N"] for r in rows]),
                peak_moment_Nm=describe([r["peak_moment_Nm"] for r in rows]),
                assembly_ms=describe([r["assembly_ms"] for r in rows]),
                rollout_reasons=dict(Counter(r["reason"] for r in rows)))


def regime(rows):
    methods = group(rows,"method")
    result = dict(methods={m:stats(s) for (m,),s in methods.items()}, gates={})
    for m in FUSION:
        s = methods[m,]
        result["gates"][m] = dict(calibrated=distribution(s),
                                  xjc=distribution([dict(phase=r["xjc_phase"]) for r in s]),
                                  reasons=dict(Counter(r["gate_reason"] for r in s)),
                                  excluded_frame=sum(not r["frame_contains_truth"] for r in s),
                                  excluded_initial=sum(not r["initial_check"] for r in s))
    return result


def pairs(rows):
    result = []
    for (label,), s in group(rows, "regime").items():
        methods = group(s,"method")
        for m in FUSION:
            for ref in (*CONTROLS, FUSION[0]):
                if m == ref:
                    continue
                lookup = {r["case"]:r for r in methods[ref,]}
                for scope in ("all", "IV", "IV_frame_retained"):
                    arm = [r for r in methods[m,] if scope=="all" or
                           (r["phase"]=="IV" and (scope=="IV" or r["frame_contains_truth"]))]
                    for policy, pre in (("strict","strict_"), ("with_fallback","")):
                        for k in ENDPOINTS:
                            left = [lookup[r["case"]][pre+k] for r in arm]
                            right = [r[pre+k] for r in arm]
                            counts = fourfold(left,right) if arm else dict(n=0)
                            result.append(dict(regime=label, left=ref, right=m, phase=scope,
                                               policy=policy, endpoint=k, **counts,
                                               net_rescue_rate=(sum(right)-sum(left))/len(arm) if arm else None))
    return result


def breakdown(s):
    values = [r["nonempty_area_ratio"] for r in s if not r["empty_joint"]]
    return dict(n=len(s), retained_frame=sum(r["frame_contains_truth"] for r in s),
                retained_initial=sum(r["initial_check"] for r in s),
                retained_sample=sum(r["sample_contains_truth"] for r in s),
                empty=len(s)-len(values), mean_nonempty_ratio=np.mean(values) if values else None,
                initial_reasons=dict(Counter(r["initial_reason"] for r in s)),
                frame_reasons=dict(Counter(r["frame_reason"] for r in s)),
                rho_mm=describe([r["rho_mm"] for r in s]))


def timings(audit, rows):
    return dict(unit="ms", clock="perf_counter_ns",
                serial="Paired preload decisions at cap zero, including CAD, LP and fallback",
                paired={m:describe([r["ms"] for r in audit if r["model"]==m]) for m in ("A4","A5")},
                strata={"/".join(k):describe([r["ms"] for r in v])
                        for k,v in group(audit,"family","budget","model").items()},
                concurrent_rollout_decisions={m:describe([r["ms"] for r in s])
                                               for (m,),s in group(rows,"method").items()})


def audit_inputs():
    rows = load("multipoint_audit.csv")
    blocks = group(rows,"case")
    if len(blocks)!=176 or len(rows)!=704:
        raise ValueError("preload sample count")
    for s in blocks.values():
        if (len(group(s,"prefix","source","sample","fork","fz_N"))!=1 or
                set(group(s,"budget","model"))!={(b,m) for b in (CAL,XJC) for m in ("A4","A5")}):
            raise ValueError("unmatched audit")
    for r in rows:
        r["family"] = r["group"].split("_")[0]
        if (r["sample"]!=r["fork"]-2 or r["ms"]<=0 or
                not 3<=r["min_block_N"]<=r["fz_N"]<=r["max_block_N"]<=4.5 or
                r["empty_joint"]!=(r["nonempty_area_ratio"] is None)):
            raise ValueError("invalid window")
    return rows


def aggregate(audit, grid, rows):
    cells = group(grid,"group","radius","angle","budget","method")
    if len(cells)!=840 or len(grid)!=840:
        raise ValueError("grid coverage")
    sweep = {}
    for k, s in group(grid,"group","budget","method").items():
        if len(s)!=42 or any(sum(r[p] for p in "I II III IV V".split())!=r["n"] for r in s):
            raise ValueError("phase counts")
        top = max(s,key=lambda r:r["IV"])
        sweep["/".join(k)] = dict(n=sum(r["n"] for r in s), iv=sum(r["IV"] for r in s),
                                  iv_cells=sum(r["IV"]>0 for r in s), best_n=top["IV"],
                                  first_max=[top["radius"],top["angle"]] if top["IV"] else None)
    return dict(seed=SEED, endpoints=ENDPOINTS, windows=len(rows)//8, records=len(rows),
                distinct_trajectories=len(group(rows,"trajectory_sha256")),
                budgets={"/".join(k):[s[0]["eps_f"],s[0]["eps_tau"]]
                         for k,s in group(audit,"family","budget").items()},
                audit={"/".join(k):breakdown(v) for k,v in group(audit,"family","budget","model").items()},
                grid=sweep,
                regimes={k:regime(v) for (k,),v in group(rows,"regime").items()},
                fixtures={"/".join(k):regime(v) for k,v in group(rows,"regime","group").items()},
                overall=regime(rows))


def analyze():
    audit, grid, rows = audit_inputs(), load("phase_grid.csv"), load("closed_loop_summary.csv")
    validate(rows)
    write_csv(OUT/"closed_loop_pairs.csv", pairs(rows))
    metrics = aggregate(audit, grid, rows)
    metrics["versions"] = dict(python=platform.python_version(), scipy=scipy.__version__,
                               numpy=np.__version__, mujoco=mujoco.__version__)
    metrics["sha256"] = {p.name:sha256(p.read_bytes()).hexdigest() for p in sorted(OUT.glob("*.csv"))}
    for path, data in (("metrics.json",metrics), ("timing.json",timings(audit,rows))):
        (OUT/path).write_text(json.dumps(data, indent=2, allow_nan=False)+"\n")
    from .a5_figures import draw
    draw(grid, metrics["regimes"])
    print("Verified 704 audit decisions, 840 grid cells, 288 matched windows and 2304 outcomes.")


if __name__ == "__main__":
    analyze()
