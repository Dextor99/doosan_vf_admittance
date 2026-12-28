"""Verify published data and replay PG-3T on frozen observation streams, without integration."""
from collections import Counter
import json
from pathlib import Path

import numpy as np

from Gemini.sprint1.src import s1_boundary_evidence as boundary
from Gemini.sprint1.src import s1_final_run as final
from Gemini.sprint1.src.a2_geometry import endpoints
from Gemini.sprint1.src.a4_evidence import write_csv
from Gemini.sprint1.src.a6_evidence import load
from Gemini.sprint1.src.a6_set_carving import Reading
from Gemini.sprint1.src.s1_final_archive import digest, vision
from Gemini.sprint1.src.s1_final_evidence import inputs, PG, Controller
from .windows_final import file_hash, ROOT, reference


def trace(v, row, level):
    controller = Controller(v, PG)
    decision = controller.start()
    error = np.zeros(3)
    stopped = False
    for obs in json.loads(row["probes"]):
        if decision.status != "probe" or stopped:
            raise ValueError("different probe count: " + row["case"])
        error = np.maximum(error, np.abs(np.subtract(decision.action, obs[:3])))
        if obs[5] == 0:
            stopped = True
        else:
            if obs[4]-obs[3] != 2 or obs[5] not in (1, 30) or len(obs) != 13:
                raise ValueError("observation chronology")
            decision = controller.observe(decision, Reading(obs[6], tuple(obs[7:])))
    target = json.loads(row["action"]) if "action" in row else [row[k] for k in ("ux","uy","phi")]
    error = np.maximum(error, np.abs(np.subtract(decision.action, target)))
    if not np.isfinite(error).all():
        raise ValueError("nonfinite action")
    return dict(decision_equal=("probe_stop" if stopped else decision.status) == row["decision"],
                tier_equal=controller.route["tier"] == level,
                max_xy_mm=float(max(error[:2])), max_yaw_deg=float(error[2]))


def main():
    reference()
    full, routes = inputs()
    out = ROOT/"outputs"/"windows_archive_audit"
    out.mkdir(exist_ok=True, parents=True)
    reports = []
    for name, folder, rows, jobs, key, pose in (
            ("FINAL", final.OUT, full, final.jobs(), final.key, final.initial_pose),
            ("BOUNDARY", boundary.OUT, load(boundary.OUT/"summary.csv"), boundary.jobs(),
             boundary.key, boundary.initial_pose)):
        meta = json.loads((folder/"metrics.json").read_bytes())
        for filename, expected in meta["sha256"].items():
            if file_hash(folder/filename) != expected:
                raise ValueError("changed evidence: " + filename)
        index = {key(j): j for j in jobs}
        recorded = {r["case"]: r for r in routes} if name == "FINAL" else {}
        if len(rows) != (2496 if name == "FINAL" else 1824):
            raise ValueError("row count")
        seen = set()
        for r in rows:
            if (any(r[k] != v for k, v in endpoints(r).items()) or
                    r["load"] != (r["stop"] == "load") or
                    r["load"] != (r["peak_force_N"] > 12 or r["peak_moment_Nm"] > .5)):
                raise ValueError("endpoint: " + r["case"])
            if r["method"] != PG:
                continue
            case = r["case"]
            a = recorded.get(case, r)
            if case in seen:
                raise ValueError("duplicate PG-3T case")
            seen.add(case)
            report = dict(dataset=r.get("dataset", name), case=case,
                          pose_equal=(digest(pose(index[case])) == a["pose_hash"] if case in index else None))
            report.update(trace(vision(a), r, a["tier"]))
            reports.append(report)
        if not set(index) <= seen or len(seen) != (448 if name == "FINAL" else 304):
            raise ValueError("PG-3T coverage")
        print(name, len(rows), "checked endpoints;", len(seen), "frozen-input replays", flush=True)
    write_csv(out/"replay.csv", reports)
    for name in sorted({r["dataset"] for r in reports}):
        block = [r for r in reports if r["dataset"] == name]
        print(name, len(block), Counter(r["pose_equal"] for r in block),
              {k:max(r[k] for r in block) for k in ("max_xy_mm","max_yaw_deg")})
    if any(not r["decision_equal"] or not r["tier_equal"] for r in reports):
        raise SystemExit("decision or tier mismatch")


if __name__ == "__main__":
    main()
