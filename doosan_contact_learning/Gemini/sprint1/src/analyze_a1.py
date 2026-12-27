"""Rebuild A1 audit, stratified metrics and figures from the compact CSV."""
from collections import Counter, defaultdict
import csv
import json
from hashlib import sha256
import platform

import mujoco
import numpy as np
import scipy
from experiments.v70_boundary import boundary
from .run_a1 import GAPS, MIRROR, MODES, OUT, grid, historical, mirror_cases

ENDPOINTS = ("strict_ok", "physically_seated")


def decoded(k, s):
    if k in (*ENDPOINTS, "lateral_gate"):
        return {"True": True, "False": False}[s]
    if k in ("case", "mode", "group", "first_side", "reason"):
        return s
    if not s:
        return None
    value = float(s)
    if not np.isfinite(value):
        raise ValueError(k)
    return value


def load(path):
    with path.open(encoding="utf-8", newline="") as f:
        return [{k: decoded(k, v) for k, v in r.items()} for r in csv.DictReader(f)]


def audit(rows):
    # Exact multiset: omissions, duplicates and changes to a factor all fail.
    factors = ("group", "case", "target_gap_mm", "yaw_deg", "az_deg", "rim_mm", "post_mm",
               "mu", "contact_ms", "height_mm", "clearance_mm", "mode", "Kxy_N_mm",
               "lateral_gate", "seed")
    cases = [(t, m, k) for t in [*grid(), *historical()] for m, k in MODES.items()]
    cases.extend((t, MIRROR, 4.) for t in mirror_cases())
    expected = Counter((t.group, t.case, t.gap, t.yaw, t.az, t.rim, t.post, t.mu, t.tau,
                        t.height, t.clearance, m, k, t.group == "D12", 76001+2*t.parent)
                       for t, m, k in cases)
    actual = Counter(tuple(r[k] for k in factors) for r in rows)
    if actual != expected or len(rows) != 1960:
        raise ValueError("incomplete or altered matched matrix")
    for r in rows:
        release = r["release_step"]
        over = r["peak_force_N"] > 12 or r["peak_moment_Nm"] > .5
        ready = (not over and release >= 300 and r["steps"] == release + 300
                 and r["min_floor_N"] > .1 and r["slip_mm"] <= 1 and r["depth_error_mm"] <= 1)
        eval_outer = r["min_outer_margin_mm"] - (r["clearance_mm"] - 3)
        strict = ready and min(eval_outer, r["min_post_margin_mm"]) >= .1
        ticks = int(((release or r["steps"]) - r["fork"] - 1400) // 20)
        if (ready != r["physically_seated"] or strict != r["strict_ok"]
                or strict != (r["reason"] == "ok") or over != (r["reason"] == "load")
                or bool(release) != (r["release_lat_force_N"] is not None)
                or r["updates"] != (ticks if r["mode"] in ("admittance_xy", MIRROR) else 0)):
            raise ValueError(f"inconsistent {r['case']} {r['mode']}")


def groups(rows, *fields):
    sets = defaultdict(list)
    for r in rows:
        sets[tuple(r[k] for k in fields)].append(r)
    return sets


def counts(rows):
    return dict(n=len(rows), **{k: sum(r[k] for r in rows) for k in ENDPOINTS},
                no_side_load=sum(r["physically_seated"] and
                                 max(r["pre_rim_peak_N"], r["pre_post_peak_N"]) == 0 for r in rows),
                fixture_strict=sum(r["physically_seated"] and
                                   min(r["min_outer_margin_mm"], r["min_post_margin_mm"]) >= .1
                                   for r in rows),
                mesh_strict=sum(r["physically_seated"] and
                                min(r["mesh_outer_mm"], r["mesh_post_mm"]) >= .1 for r in rows),
                reasons=dict(Counter(r["reason"] for r in rows)))


def quantiles(xs):
    if not xs:
        return {"n": 0}
    return dict(n=len(xs), **dict(zip(("p50", "p95", "p99", "max"),
                                      np.percentile(xs, (50, 95, 99, 100)))))


def summary(rows):
    return dict(**counts(rows), **{
        key: quantiles([r[key] for r in rows if r[key] is not None])
        for key in ("peak_force_N", "peak_moment_Nm", "release_lat_force_N")})


def edges(rows, key):
    """From +1 down, report last contiguous pass and any isolated later wins."""
    passed = {r["target_gap_mm"] for r in rows if r[key]}
    first_fail = next((i for i, g in enumerate(GAPS) if g not in passed), len(GAPS))
    return dict(last_pass_mm=GAPS[first_fail-1] if first_fail else None,
                first_fail_mm=GAPS[first_fail] if first_fail < len(GAPS) else None,
                later_passes_mm=[g for g in GAPS[first_fail:] if g in passed])


def compare_tau(rows):
    pairs = groups(rows, "case", "rim_mm", "mode")
    left, right = [], []
    for pair in pairs.values():
        a, b = sorted(pair, key=lambda r: -r["contact_ms"])
        left.append(a)
        right.append(b)
    transitions = {}
    for key in ENDPOINTS:
        transitions[key] = dict(Counter(f"{int(a[key])}->{int(b[key])}" for a, b in zip(left, right)))
    df = [b["peak_force_N"] - a["peak_force_N"] for a, b in zip(left, right)]
    return dict(ms3=summary(left), ms1=summary(right), paired_3_to_1=transitions,
                delta_peak_force_N=quantiles(df))


def mirror_sensitivity(rows):
    def index(r):
        return r["group"], r["case"], r["rim_mm"], r["post_mm"], r["mu"], r["contact_ms"]
    ref = {index(r): r for r in rows if r["mode"] == "admittance_xy"}
    mirrors = [r for r in rows if r["mode"] == MIRROR]
    out = []
    for (g, w), rev in groups(mirrors, "group", "rim_mm").items():
        base = [ref[index(r)] for r in rev]
        transitions = {k: dict(Counter(f"{int(a[k])}->{int(b[k])}" for a, b in zip(base, rev)))
                       for k in ENDPOINTS}
        out.append(dict(group=g, rim_mm=w, baseline=counts(base), mirror=counts(rev),
                        transitions=transitions))
    return out


def metrics(rows):
    primary = [r for r in rows if r["mode"] in MODES]
    standard = [r for r in primary if r["group"] in ("translation", "yaw")
                and r["rim_mm"] == r["post_mm"]]
    fields = ("group", "rim_mm", "post_mm", "mu", "contact_ms", "mode")
    cells = []
    for values, s in groups(rows, *fields).items():
        cell = dict(zip(fields, values))
        if values[0] == "translation":
            cell["edges"] = {str(int(az)): {key: edges(sub, key) for key in ENDPOINTS}
                             for (az,), sub in groups(s, "az_deg").items()}
        cells.append(dict(**cell, **summary(s)))
    tau = [r for r in standard if r["mu"] == .18]
    main = [r for r in standard if r["contact_ms"] == 3]
    yaw = [r for r in main if r["group"] == "yaw"]
    limits = dict(center=boundary(3), outer_free_translation=boundary(3, True))
    beyond = [r for r in yaw if r["yaw_deg"] > limits["outer_free_translation"]]
    return dict(
        environment=dict(python=platform.python_version(), numpy=np.__version__,
                         scipy=scipy.__version__, mujoco=mujoco.__version__),
        n=len(rows), matched_sets=len(primary)//len(MODES), mirror_checks=len(rows)-len(primary),
        summary_sha256=sha256((OUT/"summary.csv").read_bytes()).hexdigest(),
        convention="Counts include all stops. Quantiles use non-null rows. Edges start at +1 mm.",
        accounting=counts(rows),
        main_3ms={g: summary(s) for (g,), s in groups(main, "group").items()},
        main_by_chamfer=[dict(group=g, chamfer_mm=w, mode=m, **summary(s))
                         for (g, w, m), s in groups(main, "group", "rim_mm", "mode").items()],
        yaw_limits_deg=limits, yaw_beyond_free_limit=summary(beyond),
        yaw_by_command=[dict(yaw_deg=y, mode=m, **summary(s))
                        for (y, m), s in groups(yaw, "yaw_deg", "mode").items()],
        contact_ms={g: compare_tau(s) for (g,), s in groups(tau, "group").items()},
        mirror_sensitivity=mirror_sensitivity(rows),
        cells=cells)


def analyze():
    rows = load(OUT/"summary.csv")
    audit(rows)
    data = metrics(rows)
    (OUT/"metrics.json").write_text(json.dumps(data, indent=2, allow_nan=False) + "\n",
                                    encoding="utf-8")
    from .figures import plot
    plot(rows, data["yaw_limits_deg"], OUT/"figures")
    print(f"Validated {len(rows)} rows and {data['matched_sets']} matched sets.")


if __name__ == "__main__":
    analyze()
