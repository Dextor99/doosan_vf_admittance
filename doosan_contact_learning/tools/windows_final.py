"""Re-run S1-Final B without writing to either Linux archive."""
import argparse
from concurrent.futures import ProcessPoolExecutor
from hashlib import sha256
import json
from pathlib import Path
import platform

import mujoco
import numpy as np
import scipy
from scipy.stats import binomtest

from Gemini.sprint1.src import s1_final_run as run
from Gemini.sprint1.src.a2_geometry import endpoints
from Gemini.sprint1.src.a4_evidence import write_csv
from Gemini.sprint1.src.s1_final_archive import digest, publish_case
from Gemini.sprint1.src.s1_final_evidence import inputs, OUTCOMES, BLIND, PG

ROOT = Path(__file__).resolve().parents[1]


def file_hash(path):
    return sha256(path.read_bytes()).hexdigest()


def simulate(arg):
    folder, job = arg
    run.LOCAL = folder
    return run.run_case(job)


def reference():
    manifest = json.loads((run.OUT / "metrics.json").read_bytes())
    for name in ("summary.csv", "routing_audit.csv", "pairs.csv"):
        if file_hash(run.OUT / name) != manifest["sha256"][name]:
            raise ValueError("Linux archive changed: " + name)
    rows, routes = inputs()
    rows = [r for r in rows if r["dataset"] == "B"]
    routes = [r for r in routes if r["dataset"] == "B"]
    expected = {run.key(j) for j in run.jobs()}
    if (len(rows) != 960 or len(routes) != 192 or len(expected) != 192
            or {r["case"] for r in routes} != expected
            or {(r["case"], r["method"]) for r in rows} !=
               {(c, m) for c in expected for m in run.METHODS}):
        raise ValueError("duplicate or missing reference case")
    return {(r["case"], r["method"]): r for r in rows}, {a["case"]: a for a in routes}


def verify(arg):
    folder, job = arg
    case = run.key(job)
    raw = json.loads((folder / (case + ".json")).read_bytes())
    root, noise, vision = run.setup(job)
    if (tuple(raw["camera"]) != vision.camera or raw["prefix"] != run.checksum(root)
            or raw["noise"] != digest(noise) or tuple(b["method"] for b in raw["branches"]) != run.METHODS):
        raise ValueError("invalid branch point or method list: " + case)
    branches = {b["method"]: b for b in raw["branches"]}
    for b in branches.values():
        load = b["peak_force_N"] > 12 or b["peak_moment_Nm"] > .5
        if (load != (b["stop"] == "load") or b["time_ms"] != .5 * b["steps"]
                or any(b[k] != v for k, v in endpoints(b).items())):
            raise ValueError("invalid endpoint: " + case)
    # Replay the real observation sequence and check every action, gate and source.
    return publish_case("B", case, job[0], vision, run.initial_pose(job),
                        raw["prefix"], raw["noise"], branches)


def repeat_changed(arg):
    """Repeat each affected method in a fresh plant, comparing all recorded outputs."""
    folder, job, methods = arg
    case = run.key(job)
    raw = json.loads((folder / (case + ".json")).read_bytes())
    root, noise, vision = run.setup(job)
    checks = []
    for branch in raw["branches"]:
        if branch["method"] not in methods:
            continue
        result = run.roll(run.clone(root), noise, vision, branch["method"])
        again = json.loads(json.dumps(result, default=np.generic.item, allow_nan=False))
        checks.append(dict(case=case, method=branch["method"],
                           trajectory_equal=again["trajectory"] == branch["trajectory"],
                           all_fields_equal=again == branch))
    return checks


def compare(old, routing, results):
    rows, routes, delta = [], [], []
    for route, block in results:
        routes.append(route)
        case = route["case"]
        prev = routing[case]
        for row in block:
            rows.append(row)
            base = old[case, row["method"]]
            d = dict(case=case, method=row["method"], mode=row["mode"], shape=row["shape"])
            for k in ("decision", "probes_used", "stop", *OUTCOMES):
                d["linux_" + k], d["windows_" + k] = base[k], row[k]
            for k in ("peak_force_N", "peak_moment_Nm", "min_outer_margin_mm", "ux", "uy", "phi"):
                d["delta_" + k] = row[k] - base[k]
            for k in ("side_peak_N", "min_outer_margin_mm", "peak_force_N", "peak_moment_Nm",
                      "tol_out_mm", "release_step", "steps"):
                d["linux_" + k], d["windows_" + k] = base[k], row[k]
            d["trajectory_equal"] = row["trajectory"] == base["trajectory"]
            d["tier_equal"] = route["tier"] == prev["tier"]
            d["changed"] = ",".join(k for k in ("decision", "probes_used", "stop", *OUTCOMES)
                                    if row[k] != base[k])
            delta.append(d)
    if len(rows) != 960 or len({r["pose_hash"] for r in routes}) != 192:
        raise ValueError("incomplete or repeated cohort")
    summary, paired = [], []
    new = {(r["case"], r["method"]): r for r in rows}
    for system, index in (("Linux", old), ("Windows", new)):
        for method in run.METHODS:
            subset = [index[c, method] for c in routing]
            summary.append(dict(system=system, method=method, n=len(subset),
                                **{k: sum(int(r[k]) for r in subset) for k in OUTCOMES}))
        for k in OUTCOMES:
            pg = {c for c in routing if index[c, PG][k]}
            blind = {c for c in routing if index[c, BLIND][k]}
            a, b = len(pg - blind), len(blind - pg)
            paired.append(dict(system=system, endpoint=k, pg_only=a, blind_only=b,
                               both=len(pg & blind), neither=192-len(pg | blind),
                               p_two_sided=binomtest(a, a+b).pvalue if a+b else 1.))
    stats = {k: sum(a[k] == routing[a["case"]][k] for a in routes)
             for k in ("pose_hash", "noise_hash", "prefix", "tier", "source")}
    stats["exact_trajectories"] = sum(d["trajectory_equal"] for d in delta)
    stats["changed_rows"] = sum(bool(d["changed"]) for d in delta)
    stats["max_abs"] = {k: max(abs(d[k]) for d in delta) for k in delta[0] if k.startswith("delta_")}
    return stats, dict(summary=rows, routing=routes, differences=delta, totals=summary, paired=paired)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--name", required=True, help="new output folder name under outputs/")
    parser.add_argument("--workers", type=int, default=4)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--audit-only", action="store_true")
    mode.add_argument("--resume", action="store_true", help="finish an interrupted run with identical code")
    args = parser.parse_args()
    if not args.name.startswith("windows_final_") or not args.name.replace("_", "").isalnum():
        parser.error("use windows_final_ followed by an identifier")
    folder = ROOT / "outputs" / args.name
    if args.workers < 1:
        parser.error("--workers must be positive")
    if args.audit_only or args.resume:
        if not folder.is_dir():
            parser.error("missing run directory")
    else:
        folder.mkdir(parents=True)
    old, routing = reference()
    jobs = [(folder, j) for j in run.jobs()]
    expected = {run.key(j) + ".json" for _, j in jobs}
    files = {p.name for p in folder.glob("*.json")}
    if files - expected or (args.audit_only and files != expected):
        raise ValueError("unexpected or incomplete cohort")
    runtime = dict(python=platform.python_version(), os=platform.platform(),
                   mujoco=mujoco.__version__, numpy=np.__version__, scipy=scipy.__version__)
    metadata = dict(runtime=runtime, sources={
        p.relative_to(ROOT).as_posix():file_hash(p)
        for directory in ("assembly_lab", "contact_sim", "Gemini/sprint1/src")
        for p in sorted((ROOT/directory).glob("*.py"))})
    marker = folder / "environment.txt"
    if not (args.audit_only or args.resume):
        marker.write_text(json.dumps(metadata, indent=2), encoding="utf8")
    elif args.resume and (not marker.is_file() or json.loads(marker.read_bytes()) != metadata):
        raise ValueError("runtime or source changed; use a new run name")
    with ProcessPoolExecutor(args.workers) as pool:
        if not args.audit_only:
            pending = [arg for arg in jobs if run.key(arg[1]) + ".json" not in files]
            for i, case in enumerate(pool.map(simulate, pending), len(files)+1):
                print(i, case, flush=True)
        stats, tables = compare(old, routing, pool.map(verify, jobs))
        affected = {}
        for d in tables["differences"]:
            if d["changed"] or not d["tier_equal"]:
                affected.setdefault(d["case"], set()).add(d["method"])
        if affected:
            todo = [(folder, j, affected[run.key(j)]) for _, j in jobs if run.key(j) in affected]
            checks = [r for block in pool.map(repeat_changed, todo) for r in block]
            tables["repeated"] = checks
            stats["repeat_equal"] = sum(r["all_fields_equal"] for r in checks)
            stats["repeat_total"] = len(checks)
    out = folder / "audit"
    out.mkdir(exist_ok=True)
    stats["audit_environment"] = metadata
    stats["linux_reference"] = json.loads((run.OUT / "metrics.json").read_bytes())["sha256"]
    for title, table in tables.items():
        write_csv(out / (title + ".csv"), table)
    stats["sha256"] = {name+".csv": file_hash(out/(name+".csv")) for name in tables}
    stats["raw_sha256"] = {p.name: file_hash(p) for p in sorted(folder.glob("*.json"))}
    (out / "metrics.json").write_text(json.dumps(stats, indent=2, allow_nan=False), encoding="utf8")
    print(out, stats["changed_rows"], "changed rows", stats["exact_trajectories"], "exact trajectories")
    if stats.get("repeat_equal") != stats.get("repeat_total"):
        raise SystemExit("non-repeatable Windows results")


if __name__ == "__main__":
    main()
