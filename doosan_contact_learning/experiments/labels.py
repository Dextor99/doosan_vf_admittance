"""T30. Reconstruct cumulative fit from the pre-fork trace and T29 physical solves."""
from collections import Counter, defaultdict
import csv
import json
from statistics import fmean

import numpy as np

from contact_sim.fixture import PEG_HALF_LENGTH_M, PLATE_HALF_THICKNESS_M
from policy.labels import label, relative
from . import branch
from .identify import checked
from .peg_dual import save
from .records import ROOT, record_run

CONFIG = ROOT/"configs"/"labels.json"


def fit(depth, xy, penetration, parent, tol):
    clearance = parent["bore_radius_m"]-parent["peg_radius_m"]
    gap = clearance+np.maximum(parent["chamfer_m"]-depth, 0.)
    ok = (depth > 0) & (np.hypot(*xy.T)-gap <= tol) & (penetration <= tol)
    return np.where(ok, depth, 0.)


def measured(trace, parent, tol, history, row, cfg, context):
    if trace.shape != (int(row["segments"]), 401, len(branch.COLUMNS)):
        raise ValueError("invalid trace dimensions")
    # At shared boundaries the later solve owns the following interval.
    left = trace[:, :-1].reshape(-1, len(branch.COLUMNS))
    data = np.vstack((left, trace[-1, -1]))
    if not np.array_equal(data[:, 0], np.arange(branch.START, branch.START+len(data))):
        raise ValueError("physics grid mismatch")
    valid = fit(data[:, 2], data[:, 4:6], data[:, 3], parent, tol)
    stats = [branch.measure(t, parent, context) for t in trace]
    violation = any(s["violations"] for s in stats)
    if violation != (row["exit"] == "load_violation"):
        raise ValueError("exit and closed-interval peaks disagree")
    result = label(cfg, history_best_m=history, fit_m=valid, depth_m=data[:, 2],
                   lateral_n=np.hypot(left[:, 10], left[:, 11]),
                   bending_nm=np.hypot(left[:, 13], left[:, 14]), stop=row["exit"], violation=violation)
    for name, value in (("initial_fit_m", valid[0]), ("first_best_m", valid[:401].max()),
                        ("best_fit_m", valid.max()), ("final_fit_m", valid[-1]),
                        ("lateral_impulse_ns", result["impulse_ns"]), ("retreat_m", result["retreat_m"])):
        if abs(value-float(row[name])) > 1e-14:
            raise ValueError("T29 measurement drift: "+name)
    return dict(result, first_contact_steps=stats[0]["contact_steps"],
                contact_steps=sum(s["contact_steps"] for s in stats),
                bending_max_nm=max(s["bending_max_nm"] for s in stats))


def run():
    with record_run("labels", CONFIG) as rec:
        cfg = rec.parameters
        folder = ROOT/"outputs"/"branch"/cfg["branch_run"]
        meta = json.loads(checked(folder/"manifest.json", cfg["manifest_sha256"]).read_bytes())

        def file(name):
            return checked(folder/name, meta["artifact_sha256"][name])

        def table(name):
            with file(name).open() as f:
                return list(csv.DictReader(f))

        protocol = meta["parameters"]
        if (cfg["training"] is not False or cfg["action_release"] is not False
                or meta["stage"] != "branch" or meta["status"] != "completed"
                or json.loads(file("summary.json").read_bytes())["pilot"]
                or cfg["dt_s"] != branch.DT or cfg["first_s"] != branch.STEPS*branch.DT
                or cfg["horizon_s"] != protocol["max_segments"]*cfg["first_s"]):
            raise ValueError("unexpected label protocol")
        jobs, _, context = branch.inputs(protocol)
        parents = {job[1]["episode_id"]: job[1] for job in jobs}
        states = table("states.csv")
        if len(states) != len(parents) or {s["episode_id"] for s in states} != parents.keys():
            raise ValueError("incomplete diagnostic denominator")
        grouped = defaultdict(list)
        for row in table("branches.csv"):
            grouped[row["episode_id"], row["phase"]].append(row)
        labels, means, roster = [], [], []
        tol = protocol["fit_tolerance_m"]
        for state in states:
            eid = state["episode_id"]
            parent = parents[eid]
            key = dict(state, run_id=rec.path.name, source_run_id=folder.name, training=False)
            allowed = state["allowed"].split("|") if state["allowed"] else []
            prefix = np.load(file(eid+"/trace.npy"))[:branch.START+1]
            depth = PEG_HALF_LENGTH_M+PLATE_HALF_THICKNESS_M-prefix[:, 3]
            history = float(fit(depth, prefix[:, 1:3], prefix[:, 7], parent, tol).max())
            key.update(history_best_m=history)
            roster.append(key)
            for phase in ("common", "recheck"):
                part = []
                for row in grouped.pop((eid, phase), []):
                    if row["group_id"] != state["group_id"] or row["b2"] != state["b2"]:
                        raise ValueError("incorrect B2 pairing")
                    score = measured(np.load(file(row["trace"])), parent, tol, history, row, cfg, context)
                    part.append(dict(key, phase=phase, trial=int(row["trial"]), first=row["first"],
                                     exit=row["exit"], trace=row["trace"], **score))
                paired = relative(part, allowed, state["b2"], protocol[phase])
                labels.extend(paired)
                for action in allowed:
                    subset = [r for r in paired if r["first"] == action]
                    means.append(dict(key, phase=phase, first=action, trials=len(subset),
                                      **{k+"_mean": fmean(r[k] for r in subset)
                                         for k in ("Y", "A", "E", "C", "failed", "later_gain_m")}))
        if grouped:
            raise ValueError("unknown family or phase")
        save(rec.path/"states.csv", roster)
        save(rec.path/"labels.csv", labels)
        save(rec.path/"action_means.csv", means)
        rec.summary.update(states=len(states), empty=sum(not s["b2"] for s in states),
                           labels=len(labels), completed=sum(r["completed"] for r in labels),
                           failures=dict(Counter(r["failure"] for r in labels if r["failed"])),
                           action_release=False, training=False)
        for phase in ("common", "recheck"):
            summary = {}
            for action in sorted({r["first"] for r in labels}):
                part = [r for r in labels if r["first"] == action and r["phase"] == phase]
                summary[action] = dict(n=len(part), events=sum(r["E"] for r in part),
                                       failures=sum(r["failed"] for r in part),
                                       positive_A=sum(r["A"] > 0 for r in part),
                                       mean_A=fmean(r["A"] for r in part))
            rec.summary[phase] = summary
    return rec.path


if __name__ == "__main__":
    print(run())
