"""Audit, paired tables and offline geometry checks for S1-A2."""
from collections import Counter, defaultdict
import csv
from functools import lru_cache
from hashlib import sha256
import json
import platform

import mujoco
import numpy as np
import scipy
from scipy.optimize import brentq, linprog

from .a2_control import METHODS, STROKE_MM, YAW_DEG, vision_action
from .a2_geometry import FIXTURES, endpoints, solids, tolerance, walls
from .run_a2 import ENDPOINTS, OUT, PRIMARY, SEED, arms, cohort, jobs, oracle

TEXT = {"fixture", "key", "case", "prefix_sha256", "inferred_mode", "common", "arm",
        "feed", "method", "selected", "actuator", "stop", "reason"}


def decode(k, value):
    if k in TEXT:
        return value
    if k in ENDPOINTS:
        return {"True": True, "False": False}[value]
    if not value:
        return None
    v = float(value)
    if not np.isfinite(v):
        raise ValueError(k)
    return v


def read_summary():
    with (OUT/"summary.csv").open(encoding="utf-8", newline="") as f:
        return [{k: decode(k, v) for k, v in r.items()} for r in csv.DictReader(f)]


def groups(rows, *fields):
    out = defaultdict(list)
    for r in rows:
        out[tuple(r[k] for k in fields)].append(r)
    return out


def audit(rows):
    """Reject dropped stops, unequal prefixes, leaked modalities and invented M4 rows."""
    expected = Counter((FIXTURES[i].key, p, tau, arm, method)
                       for i, p, tau in jobs() for arm in arms(FIXTURES[i], p, tau)
                       for method in METHODS)
    actual = Counter((r["key"], r["parent"], r["contact_ms"], r["arm"], r["method"])
                     for r in rows)
    if expected != actual or len(rows) != 3136:
        raise ValueError("unpaired or incomplete A2 matrix")
    for (case, tau), block in groups(rows, "case", "contact_ms").items():
        fixed = ("prefix_sha256", "sample", "fork", "probe_z_mm", "probe_fz_N",
                 "common", "inferred_mode", "camera_x_mm", "camera_y_mm", "camera_yaw_deg")
        if len(groups(block, *fixed)) != 1:
            raise ValueError(f"probe or observations differ in {case} at {tau} ms")
    lookup = {f.key: (j, f) for j, f in enumerate(FIXTURES)}
    for (case, arm), block in groups(rows, "case", "arm").items():
        a, b, c, d = sorted(block, key=lambda r: r["method"])
        i, f = lookup[a["key"]]
        parent = int(a["parent"])
        pose, camera = (x[parent] for x in cohort(i))
        if case != f"{f.key}-{parent:02d}" or d != oracle([a, b, c]):
            raise ValueError(f"invalid case or oracle {case}")
        for r in block:
            if (r["fixture"] != f.name or (r["c_in_mm"], r["c_out_mm"]) != (f.inner, f.outer)
                    or r["tol_in_mm"] != tolerance(f.inner) or r["tol_out_mm"] != tolerance(f.outer)
                    or (r["min_outer_margin_mm"] is None) != (f.outer is None)
                    or (r["min_post_margin_mm"] is None) != (f.inner is None)
                    or (r["actuator"] == "K4") != arm.startswith("K4")
                    or (r["feed"] == "slow") != arm.startswith("slow")):
                raise ValueError(f"fixture mismatch {case}")
            if any(r[k] != v for k, v in endpoints(r).items()):
                raise ValueError(f"endpoint mismatch {case}")
            if ((r["reason"] == "ok") != r["fixture_strict_ok"]
                    or bool(r["release_step"]) != (r["release_lat_force_N"] is not None)
                    or (r["peak_force_N"] > 12 or r["peak_moment_Nm"] > .5)
                    != (r["stop"] in ("load", "probe_load"))):
                raise ValueError(f"invalid stop {case}")
            if r["sample"] is not None and r["sample"] > r["fork"]-2:
                raise ValueError("future observation")
            if r["common"]:
                if r["stop"] != r["common"] or r["dx_mm"] is not None or r["fork"] != r["steps"]:
                    raise ValueError("action after probe stop")
            elif np.hypot(r["dx_mm"], r["dy_mm"]) > STROKE_MM+1e-10 or abs(r["turn_deg"]) > YAW_DEG:
                raise ValueError("action budget")
        if tuple(camera) != (a["camera_x_mm"], a["camera_y_mm"], a["camera_yaw_deg"]) or (
                tuple(pose) != (a["x_mm"], a["y_mm"], a["yaw_deg"], a["roll_deg"], a["pitch_deg"])):
            raise ValueError("mismatched inputs")
        if not a["common"]:
            np.testing.assert_allclose([a["dx_mm"], a["dy_mm"], a["turn_deg"]], vision_action(camera))
            if b["turn_deg"] != 0 or c["turn_deg"] != a["turn_deg"] or (
                    b["dx_mm"], b["dy_mm"]) != (c["dx_mm"], c["dy_mm"]):
                raise ValueError("modality mismatch")


def fourfold(a, b):
    if len(a) != len(b):
        raise ValueError("unequal denominators")
    both, first, second, neither = (sum(1 for x, y in zip(a, b) if x == u and y == v)
                                    for u, v in ((1, 1), (1, 0), (0, 1), (0, 0)))
    return dict(n=len(a), both=both, left_only=first, right_only=second, neither=neither,
                union=both+first+second, net_right_minus_left=second-first,
                gain_over_best=min(first, second), gain_over_best_rate=min(first, second)/len(a))


def paired(rows):
    table = []
    for (key, arm), cell in groups(rows, "key", "arm").items():
        parents = groups(cell, "parent")
        for endpoint in ENDPOINTS:
            bits = [[r[endpoint] for r in sorted(p, key=lambda x: x["method"])] for p in parents.values()]
            for i, j in ((0, 1), (0, 2), (1, 2)):
                table.append(dict(key=key, arm=arm, endpoint=endpoint,
                                  left=METHODS[i], right=METHODS[j],
                                  **fourfold([b[i] for b in bits], [b[j] for b in bits])))
    return table


def distribution(cell, endpoint):
    # Empirical disjoint outcomes, not prior set feasibility proofs.
    c = Counter()
    for block in groups(cell, "parent").values():
        a, b, m, _ = [r[endpoint] for r in sorted(block, key=lambda x: x["method"])]
        label = ("both" if a and b else "vision_only" if a else "wrench_only" if b
                 else "hybrid_only" if m else "none")
        c[label] += 1
    return {k: c[k] for k in ("both", "vision_only", "wrench_only", "hybrid_only", "none")}


def quantiles(rows, key):
    values = [r[key] for r in rows if r[key] is not None]
    return dict(zip(("p50", "p95", "p99", "max"), np.percentile(values, (50, 95, 99, 100)))) if values else {}


def summarize(rows):
    return dict(n=len(rows), **{k: sum(r[k] for r in rows) for k in ENDPOINTS},
                reasons=dict(Counter(r["reason"] for r in rows)),
                peak_force_N=quantiles(rows, "peak_force_N"),
                peak_moment_Nm=quantiles(rows, "peak_moment_Nm"),
                release_n=sum(bool(r["release_step"]) for r in rows),
                release_lat_force_N=quantiles(rows, "release_lat_force_N"))


@lru_cache(maxsize=10)
def angles(f):
    """Offline zero-margin outer-wall limits, allowing arbitrary translation."""
    n, b = walls(f)
    verts = solids(f)[0][::2, :2]

    def slack(angle):
        t = np.radians(angle)
        c, s = np.cos(t), np.sin(t)
        rotated = verts @ np.array([[c, s], [-s, c]])
        rhs = b - (rotated @ n.T).max(axis=0)
        lp = linprog([0., 0., -1.], np.c_[n, np.ones(len(n))], rhs, bounds=(None, None))
        if not lp.success:
            raise ValueError(lp.message)
        return -lp.fun
    return brentq(slack, -20, 0), brentq(slack, 0, 20)


def check_geometry(f, rows):
    """Offline checks only. Nominal targets do not determine any endpoint."""
    valid = [r for r in rows if not r["common"]]
    if f.outer is None:
        out = {}
        for (method,), s in groups(valid, "method").items():
            if method == METHODS[3]:
                continue
            ideal = []
            for r in s:
                t = np.array([r["x_mm"], r["y_mm"]])
                u = np.array([r["dx_mm"], r["dy_mm"]])
                # Radius squared by the cosine law, including zero stroke.
                residual2 = t@t + u@u + 2*t@u
                ideal.append(residual2 <= (f.inner-tolerance(f.inner))**2)
            out[method] = fourfold(ideal, [r["fixture_strict_ok"] for r in s])
        return dict(ideal_circle_vs_dynamic=out)
    lo, hi = angles(f)
    outside = inside = rescued = 0
    gains = {k: [] for k in ENDPOINTS}
    for block in groups(valid, "parent").values():
        a, b, c, _ = sorted(block, key=lambda r: r["method"])
        yaw = b["yaw_deg"]
        if not lo <= yaw <= hi:
            outside += 1
            if lo <= yaw+c["turn_deg"] <= hi:
                inside += 1
                for k in ENDPOINTS:
                    if not b[k] and c[k]:
                        gains[k].append(b["case"])
                rescued += int(not a["fixture_strict_ok"] and not b["fixture_strict_ok"]
                               and c["fixture_strict_ok"])
    return dict(outer_free_limit_deg=[lo, hi], m2_beyond=outside, m3_back_inside=inside,
                m2_to_m3_wins_after_yaw_return=gains, strict_hybrid_only_after_yaw_return=rescued)


def controls(rows):
    ref = {(r["case"], r["method"]): r for r in rows if r["arm"] == PRIMARY}
    table = []
    for (key, arm, method), cell in groups(rows, "key", "arm", "method").items():
        if arm != PRIMARY:
            base = [ref[r["case"], method] for r in cell]
            table.append(dict(key=key, arm=arm, method=method, n=len(cell),
                              **{k: fourfold([r[k] for r in base], [r[k] for r in cell])
                                 for k in ENDPOINTS}))
    return table


def metrics(rows):
    cells = []
    lookup = {f.key: f for f in FIXTURES}
    for (key, arm), cell in groups(rows, "key", "arm").items():
        methods = {m: summarize(v) for (m,), v in groups(cell, "method").items()}
        dist = {k: distribution(cell, k) for k in ENDPOINTS}
        entry = dict(key=key, arm=arm, methods=methods, outcomes=dist,
                     inferred_modes=dict(Counter(r["inferred_mode"] for r in cell if r["method"] == METHODS[0])))
        if arm == PRIMARY:
            entry["geometry"] = check_geometry(lookup[key], cell)
        cells.append(entry)
    return dict(environment=dict(python=platform.python_version(), numpy=np.__version__,
                                 mujoco=mujoco.__version__, scipy=scipy.__version__),
                seed=SEED, n_records=len(rows), unique_probes=len(groups(rows, "case", "contact_ms")),
                matched_sets=len(rows)//4, online_branches=sum(r["method"] != METHODS[3]
                                                               and not r["common"] for r in rows),
                summary_sha256=sha256((OUT/"summary.csv").read_bytes()).hexdigest(),
                control_pairs_left_main=controls(rows), cells=cells)


def analyze():
    rows = read_summary()
    audit(rows)
    table = paired(rows)
    with (OUT/"complementarity_2x2.csv").open("w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=list(table[0]), lineterminator="\n")
        writer.writeheader()
        writer.writerows(table)
    data = metrics(rows)
    (OUT/"metrics.json").write_text(json.dumps(data, indent=2, allow_nan=False)+"\n", encoding="utf-8")
    from .a2_figure import plot
    plot(data, OUT/"figures")
    print(f"Audit passed for {len(rows)} rows and {len(table)} paired tables.")


if __name__ == "__main__":
    analyze()
