"""Rebuild all statistics and the main figure from the two public CSVs."""
from collections import Counter, defaultdict
from hashlib import sha256
import json

import numpy as np
from scipy.stats import binomtest

from .a2_geometry import endpoints, tolerance
from .a4_evidence import group, write_csv
from .a4_protocol import ENDPOINTS
from .a5_protocol import read
from .a6_evidence import load
from .a6_gsp import EXIT, F2, M4, PRIOR, BLIND
from .a6_protocol import OUT as A6, jobs as old_jobs, key as old_key, specs, FIXTURES
from .analyze_a2 import fourfold
from .analyze_a4 import describe
from .s1_final_archive import SCORE, STRICT, digest, replay, vision
from .s1_final_policy import Controller, PG, RIGID, METHODS, tier
from .s1_final_run import OUT, SPECS, jobs, key, initial_pose

OUTCOMES = (*ENDPOINTS, "load")
TOTALS = ("ALL", "A", "B", "B1", "B2", "C0", "H1", "H2", *SPECS)


def inputs():
    return load(OUT/"summary.csv"), load(OUT/"routing_audit.csv")


def audit(rows, routes, full=False):
    cells = group(rows, "case", "method")
    archived = group(load(A6/"summary.csv"), "case", "method")
    lookup = {a["case"]: a for a in routes}
    old = {old_key(j): j for j in old_jobs()}
    new = {key(j): j for j in jobs()}
    if (len(lookup) != len(routes) or set(lookup) != set(old) | set(new)
            or len(rows) != 2496 or len(cells) != len(rows)):
        raise ValueError("incomplete paired matrix")
    poses = [digest(initial_pose(j)) for j in new.values()]
    if len(set(poses)) != 192 or set(poses).intersection(lookup[c]["pose_hash"] for c in old):
        raise ValueError("held-out pose reused")
    for case, a in lookup.items():
        v = vision(a)
        if case in old:
            mode, i, _ = old[case]
            f = FIXTURES[i]
            spec = ("A", mode, f.name, f.outer, *specs(mode, f))
            required = (*METHODS, F2)
        else:
            j = new[case]
            spec = ("B", j[0], j[1], *SPECS[j[0]])
            required = METHODS
            if digest(initial_pose(j)) != a["pose_hash"]:
                raise ValueError("held-out pose hash")
        if spec != tuple(a[k] for k in ("dataset", "mode", "shape", "c_out_mm", "bevel", "radius", "angle")):
            raise ValueError("CAD parameters")
        if (a["cap"] != min(.5, v.bevel*.5) or not 0 <= a["p_hit"] <= 1 or
                a["tier"] != tier(a["phase_II"], a["p_hit"]) or
                a["rigid_tier"] != tier(a["rigid_phase_II"], a["p_hit"]) or
                a["source"] != {1:F2 if case in old else PG, 2:M4, 3:BLIND}[a["tier"]] or
                a["rigid_source"] != {1:PRIOR, 2:M4, 3:BLIND}[a["rigid_tier"]]):
            raise ValueError("gate")
        pg = cells[case, PG][0]
        ref = cells[case, a["source"]][0]
        if (any(pg[k] != ref[k] for k in (*SCORE, "probes", "ux", "uy", "phi", "decision"))
                or pg["trajectory"] != a["trajectory"]
                or cells[case, a["rigid_source"]][0]["trajectory"] != a["rigid_trajectory"]):
            raise ValueError("trajectory reuse")
        for m in required:
            r, = cells[case, m]
            steps = json.loads(r["probes"])
            if (any(r[k] != a[k] for k in ("dataset", "mode", "shape", "c_out_mm"))
                    or r["tol_out_mm"] != tolerance(v.fixture.outer)
                    or r["time_ms"] != .5*r["steps"] or len(steps) != r["probes_used"]
                    or r["load"] != (r["stop"] == "load")
                    or r["load"] != (r["peak_force_N"] > 12 or r["peak_moment_Nm"] > .5)
                    or any(r[k] != val for k, val in endpoints(r).items())):
                raise ValueError("endpoint or physical protocol")
            if case in old and m != PG:
                base, = archived[case, m]
                if (any(base[k] != r[k] for k in (*SCORE, "decision", "ux", "uy", "phi", "probes_used"))
                        or any(a[k] != base[k] for k in ("prefix", "camera_x", "camera_y", "camera_yaw"))):
                    raise ValueError("A6 baseline changed")
            if m == F2:
                continue
            times = json.loads(r["serial_ms"])
            if len(times) != len(steps)+1-(r["decision"] == "probe_stop") or min(times) <= 0:
                raise ValueError("timing")
            if full:
                route, _ = replay(v, m, steps, [r["ux"], r["uy"], r["phi"]], r["decision"])
                if any(a[k] != val for k, val in route.items()):
                    raise ValueError("decision replay")


def expanded(rows, routes):
    lookup = {a["case"]:a for a in routes}
    for r in rows:
        a = lookup[r["case"]]
        item = dict(r, pose=a["pose_hash"], tier=a["tier"], rigid_tier=a["rigid_tier"])
        yield item
        if r["method"] == a["rigid_source"]:
            yield dict(item, method=RIGID)
        if r["method"] == F2:
            strict = dict(item, method=STRICT)
            if r["decision"] == EXIT:
                strict.update({k:False for k in OUTCOMES})
                strict["time_ms"] = .5*json.loads(r["probes"])[-1][4]
            yield strict


def strata(rows, routes):
    groups = defaultdict(list)
    for r in expanded(rows, routes):
        labels = ["ALL", r["dataset"], r["mode"]]
        if r["dataset"] == "B":
            labels.append("B1" if r["shape"].startswith("G5") else "B2")
        labels.append(f"{r['mode']}/{r['shape'][:2]}/{r['c_out_mm']:g}")
        for label in labels:
            if label == "ALL" and r["method"] in (F2, STRICT):
                continue
            groups[label].append(r)
    return {k:group(s, "method") for k, s in groups.items()}


def stats(block):
    levels = "rigid_tier" if block[0]["method"] == RIGID else "tier"
    return dict(n=len(block), counts=[sum(r[k] for r in block) for k in OUTCOMES],
                probes_mean=np.mean([r["probes_used"] for r in block]),
                probes_p95=np.percentile([r["probes_used"] for r in block], 95),
                seconds=describe([r["time_ms"]*.001 for r in block]),
                seconds_mean=np.mean([r["time_ms"]*.001 for r in block]),
                tiers=[sum(r[levels] == i for r in block) for i in (1, 2, 3)]
                if block[0]["method"] in (PG, RIGID) else None)


def dominates(a, b):
    def benefits(d):
        p, n, s, load = d["counts"]
        return np.array([p, n, s, -load, -d["seconds"]["p50"], -d["probes_mean"]])
    x, y = benefits(a), benefits(b)
    return bool(np.all(x >= y) and np.any(x > y))


def metrics(groups, routes):
    cells = {label:{m:stats(block) for (m,), block in methods.items()}
             for label, methods in groups.items()}
    front = {}
    for label, cell in cells.items():
        front[label] = [m for m in METHODS if not any(dominates(cell[x], cell[m]) for x in METHODS)]
    return dict(cells=cells, pareto_common=front, outcomes=OUTCOMES,
                changed_tier=sum(a["tier"] != a["rigid_tier"] for a in routes),
                changed_path=sum(a["trajectory"] != a["rigid_trajectory"] for a in routes),
                max_fine_delta=max(abs(a["p_hit"]-a["p_hit_fine"]) for a in routes),
                max_polygon_delta=max(abs(a["p_hit"]-a["p_hit_32"]) for a in routes),
                alternate_gate_changes=sum(any((a[k] >= .5) != (a["p_hit"] >= .5)
                                           for k in ("p_hit_32", "p_hit_fine")) for a in routes))


def clustered(delta):
    """Exact paired sign-flip sensitivity, jointly swapping repeated poses."""
    ways = Counter({0:1})
    for d in delta.values():
        if d:
            counts = Counter()
            for value, n in ways.items():
                counts[value+d] += n
                counts[value-d] += n
            ways = counts
    observed = abs(sum(delta.values()))
    return sum(n for x, n in ways.items() if abs(x) >= observed)/sum(ways.values())


def pairs(groups):
    result = []
    for label, methods in groups.items():
        right = {r["case"]:r for r in methods[PG,]}
        for (m,), block in methods.items():
            if m == PG:
                continue
            for k in OUTCOMES:
                a = [r[k] for r in block]
                b = [right[r["case"]][k] for r in block]
                counts = fourfold(a, b)
                d = counts["right_only"]+counts["left_only"]
                delta = Counter()
                for r, x, y in zip(block, a, b):
                    delta[r["pose"]] += int(y)-int(x)
                result.append(dict(scope=label, left=m, right=PG, endpoint=k, **counts,
                                   mcnemar_exact_p=binomtest(counts["right_only"], d).pvalue if d else 1.,
                                   unique_poses=len(delta), pose_swap_p=clustered(delta)))
    return result


def timing(groups):
    def clock(rows):
        times = [json.loads(r["serial_ms"]) for r in rows]
        return dict(n=len(times), first=describe([t[0] for t in times]),
                    step=describe([v for t in times for v in t]), total=describe([sum(t) for t in times]))
    return dict(unit="ms", clock="perf_counter_ns", protocol="serial replay, no integration or scoring",
                scopes={label:{m:clock(groups[label][m,]) for m in METHODS} for label in TOTALS})


def analyze():
    rows, routes = inputs()
    audit(rows, routes)
    groups = strata(rows, routes)
    data = metrics(groups, routes)
    write_csv(OUT/"pairs.csv", pairs(groups))
    data["sha256"] = {p.name:sha256(p.read_bytes()).hexdigest() for p in sorted(OUT.glob("*.csv"))}
    for name, obj in (("metrics", data), ("timing", timing(groups))):
        (OUT/(name+".json")).write_text(json.dumps(obj, indent=2, allow_nan=False)+"\n")
    from .s1_final_figure import draw
    draw(data)
    print("Verified paired rows, gate and outcomes", len(rows), len(routes))


if __name__ == "__main__":
    analyze()
