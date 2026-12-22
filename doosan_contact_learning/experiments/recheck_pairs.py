"""Frozen T25b first-segment bending pairs only. Never assign continuation returns."""
from collections import Counter, defaultdict
from concurrent.futures import ProcessPoolExecutor
import json

import numpy as np

from contact_sim.snapshot import Snapshot
from . import action_domain, branch, peak_data
from .pair_resolution import order
from .peg_dual import Audit, save
from .peg_pilot import simulate
from .recheck import CONFIG, archive, inputs, rows
from .records import ROOT, record_run


def replay(job):
    (settings, parent, group, deltas, path), pairs, cfg, trials, tie, original = job
    eid = parent["episode_id"]
    folder = path/eid
    folder.mkdir()
    audit = Audit()
    if simulate(settings, parent, folder, audit=audit)["status"] != "ok":
        raise ValueError("prefix failed")
    if (folder/"visible.json").read_bytes() != (original/eid/"visible.json").read_bytes():
        raise ValueError("R2 observation drift")
    actions = sorted({p[k] for p in pairs for k in ("a", "b")})
    if len(actions) != 11 or len({(p["a"], p["b"]) for p in pairs}) != 55:
        raise ValueError("incomplete R2 pairs")
    out = []
    for t in [None, *trials]:
        run = audit.snap.restore()
        if t is not None:
            run.forces_n = branch.disturbance(cfg, parent["seed"], t)
        snap = Snapshot.capture(run, eid)
        loads = {}
        for a in actions:
            trace = action_domain.branch(snap, deltas[a], settings)[0]
            if t is None:
                np.testing.assert_array_equal(trace, np.load(original/eid/(a+".npy")))
            else:
                np.save(folder/f"{t}_{a}.npy", trace)
            loads[a] = np.hypot(trace[:, -3], trace[:, -2]).max()
        for p in pairs:
            gap = loads[p["a"]]-loads[p["b"]]
            if t is None:
                if abs(gap-float(p["actual_nm"])) > 1e-15:
                    raise ValueError("original pair mismatch")
                continue
            truth = order(gap, 0., tie)
            prediction = int(p["paired_sign"])
            out.append(dict(episode_id=eid, group_id=group["group_id"], mode=p["mode"], trial=t,
                            a=p["a"], b=p["b"], supported=p["supported"], prior=p["paired_outcome"],
                            original_nm=p["actual_nm"], actual_nm=gap, tie=truth == 0,
                            reversal=truth*int(p["true_sign"]) < 0, wrong=truth*prediction < 0))
    return out


def run():
    with record_run("recheck_pairs", CONFIG) as rec:
        cfg = rec.parameters
        _, base = inputs(cfg)
        path = ROOT/"outputs"/"pair_resolution"/cfg["pairs"]
        info = archive(path, cfg["pairs_hash"], "pair_resolution")["parameters"]
        original = ROOT/"outputs"/"peak_diagnostic"/info["diagnostic_run"]
        protocol = archive(original, info["diagnostic_manifest_sha256"], "peak_diagnostic")["parameters"]
        plan, split, settings = peak_data.inputs(protocol)[:3]
        context = dict(json.loads(branch.CONFIG.read_bytes()), seed=base["seed"])
        grouped = defaultdict(list)
        for p in rows(path/"pair_resolution.csv"):
            grouped[p["episode_id"]].append(p)
        jobs = peak_data.jobs(plan, split, settings, rec.path, "diagnostic")
        tasks = [(j, grouped[j[1]["episode_id"]], context, cfg["trials"],
                  protocol["pair_tie_nm"], original) for j in jobs]
        with ProcessPoolExecutor(max_workers=6) as pool:
            result = [r for part in pool.map(replay, tasks) for r in part]
        save(rec.path/"reversals.csv", result)
        rec.summary.update(pairs=len(result), reversals=sum(r["reversal"] for r in result),
                           ties=sum(r["tie"] for r in result), wrong=sum(r["wrong"] for r in result),
                           prior=dict(Counter(r["prior"] for r in result)), training=False, action_release=False)
    return rec.path


if __name__ == "__main__":
    print(run())
