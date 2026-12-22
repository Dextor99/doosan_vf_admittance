"""Read-only T29 archive checks and paired descriptive statistics."""
import argparse
from collections import Counter
import csv
import json
from pathlib import Path

import numpy as np

from contact_sim.snapshot import Snapshot
from . import branch as b
from .identify import checked


def require(ok, detail):
    if not ok:
        raise ValueError(detail)


def audit(path):
    meta = json.loads((path/"manifest.json").read_bytes())
    require(meta["stage"] == "branch" and meta["status"] == "completed", "not a completed branch run")
    for name, digest in meta["artifact_sha256"].items():
        checked(path/name, digest)
    cfg = json.loads((path/"config.json").read_bytes())
    jobs, _, ctx = b.inputs(cfg)
    parents = {j[1]["episode_id"]: j[1] for j in jobs}

    def table(name):
        with (path/name).open() as f:
            return list(csv.DictReader(f))

    states = table("states.csv")
    summary = json.loads((path/"summary.json").read_bytes())
    expected = {cfg["pilot_episode"]} if summary["pilot"] else set(parents)
    require(len(states) == len(expected) and {s["episode_id"] for s in states} == expected,
            "incomplete state denominator")
    rows = table("branches.csv")
    index = {(r["episode_id"], int(r["trial"]), r["first"]): r for r in rows}
    segments = table("segments.csv")
    steps = {(s["episode_id"], int(s["trial"]), s["first"], int(s["segment"])): s for s in segments}
    require(len(index) == len(rows) and len(steps) == len(segments), "duplicate branch or segment")
    counts = Counter()
    groups = {}
    for state in states:
        eid = state["episode_id"]
        folder = path/eid
        view = json.loads((folder/"visible.json").read_bytes())
        d = b.decide(view, ctx)
        ids = [c.action.action_id for c in d.result.allowed]
        require(state["allowed"] == "|".join(ids) and state["b2"] == (d.choice or "")
                and state["status"] == d.status, "changed initial set")
        if not ids:
            continue
        for phase in ("common", "recheck"):
            for trial in cfg[phase]:
                forces = b.disturbance(cfg, parents[eid]["seed"], trial)
                np.testing.assert_array_equal(forces, np.load(folder/f"forces_{trial}.npy"))
                ref = index[eid, trial, d.choice]
                for aid in ids:
                    key = (eid, trial, aid)
                    row = index[key]
                    require(row["phase"] == phase and row["b2"] == d.choice, "trial or reference mismatch")
                    for field in row:
                        if field.startswith("vs_b2_"):
                            raw = field[6:]
                            require(float(row[field]) == float(row[raw])-float(ref[raw]), "bad difference")
                    file = path/row["trace"]
                    traces = np.load(file)
                    views = json.loads(file.with_suffix(".json").read_bytes())
                    cut = Snapshot.load(file.with_name(file.stem+"_first.npz"))
                    info = json.loads(cut.metadata)
                    require(info["step"] == 1600 and info["records"]["sensors"]["next_step"] == 1600
                            and cut.forces == forces.tobytes(), "wrong boundary or disturbance")
                    require(len(traces) == int(row["segments"]) == len(views)-1 and views[0] == view,
                            "missing observations")
                    if row["exit"] == "load_violation":
                        # Reproduce late violations from the first saved boundary.
                        for i in range(1, len(traces)):
                            decision = b.decide(views[i], ctx)
                            chosen = next(c for c in decision.result.allowed
                                          if c.action.action_id == decision.choice)
                            cut, replay, observed = b.segment(cut, chosen.action, views[i])
                            np.testing.assert_array_equal(replay, traces[i])
                            require(observed == views[i+1], "counterexample observation mismatch")
                            print("replayed", eid, trial, aid, i+1, decision.choice,
                                  "bending margin Nm", chosen.margins[-1],
                                  "peak Nm", np.hypot(replay[:, -3], replay[:, -2]).max())
                    reason = "horizon"
                    for i, trace in enumerate(traces):
                        seg = steps.pop((*key, i+1))
                        np.testing.assert_array_equal(trace[:, 0], b.START+i*b.STEPS+np.arange(401))
                        if i:
                            np.testing.assert_array_equal(trace[0, 2:7], traces[i-1][-1, 2:7])
                        require(seg["action"] == (b.decide(views[i], ctx).choice if i else aid),
                                "wrong continuation")
                        stats = b.measure(trace, parents[eid], ctx)
                        for k, value in stats.items():
                            require(seg[k] == value if isinstance(value, str) else float(seg[k]) == value,
                                    "bad segment "+k)
                        if stats["violations"]:
                            reason = "load_violation"
                        elif i+1 < cfg["max_segments"]:
                            if views[i+1] is None:
                                reason = "invalid_observation"
                            elif i+1 == len(traces):
                                require(not b.decide(views[i+1], ctx).choice, "early exit")
                                reason = "empty"
                        require(reason == "horizon" or i+1 == len(traces), "continued after stop")
                    require(reason == row["exit"] and len(traces) <= cfg["max_segments"], "wrong exit")
                    counts[phase, aid, reason] += 1
                    if aid != d.choice:
                        groups.setdefault((phase, state["modes"]), []).append(row)
    require(not steps and sum(counts.values()) == len(rows), "unmatched records")
    print("states", len(states), "branches", len(rows), "segments", len(segments))
    for key, n in sorted(counts.items()):
        print(*key, n)
    for key, part in sorted(groups.items()):
        print(*key, len(part), "paired differences, retreat minus advance")
        for field in ("first_depth_m", "final_depth_m", "best_fit_m", "lateral_impulse_ns"):
            values = np.array([float(r["vs_b2_"+field]) for r in part])*1e6
            print(field, "x 1e6 median", round(float(np.median(values)), 3), "positive", int(sum(values > 0)))


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("archive", type=Path)
    audit(parser.parse_args().archive)
