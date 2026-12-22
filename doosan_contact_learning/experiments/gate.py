"""T32 frozen selection, diagnostic-only rejected first segments, independent force check."""
from collections import defaultdict
from concurrent.futures import ProcessPoolExecutor
import csv
import json
from statistics import fmean, stdev

import numpy as np

from contact_sim.fixture import PEG_HALF_LENGTH_M, PLATE_HALF_THICKNESS_M
from contact_sim.snapshot import Snapshot
from policy.lookahead import mechanism
from . import branch, labels, lookahead, matching
from .identify import checked
from .peg_dual import save
from .peg_pilot import build_run
from .records import ROOT, record_run, _write_json, _sha256

CONFIG = ROOT/"configs"/"gate.json"
PROTOCOL = ROOT/"docs"/"reviews"/"20261222_T32_protocol_v1.md"
METHODS = ("G", "B2", "lookahead")


def validate(cfg):
    ids = cfg["selection_trials"]+cfg["check_trials"]+cfg["reserved_trials"]
    if (cfg["training"] is not False or cfg["action_release"] is not False
            or len(set(ids)) != len(ids) or len(cfg["selection_trials"]) != 4
            or len(cfg["check_trials"]) != 1 or cfg["extra_families"] != 0
            or not 0 <= cfg["max_empty_rate"] <= 1 or not cfg["minimum_gain"] > 0):
        raise ValueError("invalid gate design")


def freeze(rec):
    cfg = rec.parameters
    validate(cfg)
    src = ROOT/"outputs"/"matching"/cfg["matching_run"]
    meta = json.loads(checked(src/"manifest.json", cfg["matching_sha256"]).read_bytes())
    if meta["status"] != "completed" or meta["stage"] != "matching":
        raise ValueError("expected completed T31")

    def file(name):
        return checked(src/name, meta["artifact_sha256"][name])

    def read(name):
        return json.loads(file(name).read_bytes())

    bc = json.loads(checked(branch.CONFIG, cfg["branch_sha256"]).read_bytes())
    bc["seed"] = cfg["seed"]
    _, _, ctx = branch.inputs(bc)
    lc = json.loads(checked(labels.CONFIG, cfg["labels_sha256"]).read_bytes())
    la = json.loads(checked(lookahead.CONFIG, cfg["lookahead_sha256"]).read_bytes())
    settings = matching.inputs(meta["parameters"])[0]
    for name in ("matched_pairs.csv", "unmatched.csv", "distances.csv", "calipers.json"):
        (rec.path/name).write_bytes(file(name).read_bytes())
    with file("distances.csv").open() as stream:
        blocks = {r["episode_"+side]: r for r in csv.DictReader(stream) for side in ("a", "b")}
    groups = read("groups.json")
    actions, states, jobs = [], [], []
    for parent in read("plan.json")["episodes"]:
        eid = parent["episode_id"]
        block = blocks[eid]
        key = dict(schema_version=1, run_id=rec.path.name, task_id="peg", split_role="diagnostic",
                   episode_id=eid, group_id=groups[eid], block=block["block"], kind=block["kind"],
                   matched=not block["reason"], source_run_id=src.name, frame="peg_task",
                   reference_point="peg_upper_end", action_release=False, training=False)
        view = read(eid+"/visible.json")
        snap = file(eid+"/initial.npz")
        if view != matching.verify_snapshot(src/eid, meta["parameters"]):
            raise ValueError("snapshot view mismatch")
        result, methods = mechanism("peg", view, ctx[-1], ctx[1], ctx[2], la)
        key["mode"] = "|".join(result.modes)
        allowed = sorted(c.action.action_id for c in result.allowed)
        state = dict(key, allowed="|".join(allowed), count=len(allowed), missing=view is None)
        for d in methods:
            state[d.method] = d.choice or ""
            state[d.method+"_status"] = d.status
            state[d.method+"_ms"] = d.elapsed_ns/1e6
        if result != branch.decide(view, ctx).result or len(result.checks) != 11:
            raise ValueError("screening drift")
        states.append(state)
        for c in result.checks:
            actions.append(dict(key, action=c.action.action_id, allowed=c.allowed, reasons="|".join(c.reasons)))
        jobs.append((parent, key, snap, view, result, ctx, lc, settings, rec.path))
    if len(states) != 60 or len(set(groups.values())) != 60 or len(blocks) != 60:
        raise ValueError("missing parents")
    save(rec.path/"states.csv", states)
    save(rec.path/"screen.csv", actions)
    rec.event("states_frozen", _sha256(rec.path/"states.csv"))
    return jobs, states


def history(parent, settings, folder, source, tol):
    """T31 snapshots lack score history. Reconstruct only the pre-decision physical prefix."""
    run, start, _ = build_run(settings, parent, folder)
    run.forces_n = source.forces_n
    prefix = []
    for r in run.samples(contact_details=True):
        prefix.append([r[k] for k in ("x_m", "y_m", "z_m", "penetration_m")])
        if run.step == start:
            break
    if not (np.array_equal(run.data.qpos, source.data.qpos)
            and np.array_equal(run.data.qvel, source.data.qvel)):
        raise ValueError("prefix mismatch")
    a = np.array(prefix)
    np.save(folder/"prefix.npy", a)
    depth = PEG_HALF_LENGTH_M+PLATE_HALF_THICKNESS_M-a[:, 2]
    return float(labels.fit(depth, a[:, :2], a[:, 3], parent, tol).max())


def simulate(task):
    job, trials, phase = task
    parent, key, snap, view, result, ctx, lc, settings, root = job
    folder = root/key["episode_id"]
    source = Snapshot.load(snap).restore()
    tol = ctx[0]["fit_tolerance_m"]
    if phase == "selection":
        folder.mkdir()
        prior = history(parent, settings, folder, source, tol)
        _write_json(folder/"history.json", dict(best_m=prior))
    else:
        prior = json.loads((folder/"history.json").read_bytes())["best_m"]
    screens, outcomes, segments = [], [], []
    for trial in trials:
        source.forces_n = branch.disturbance(ctx[0], parent["seed"], trial)
        frozen = Snapshot.capture(source, parent["episode_id"])
        np.save(folder/f"forces_{trial}.npy", source.forces_n)
        info = dict(key, trial=trial, phase=phase)
        for c in result.checks:
            action = c.action
            if c.allowed:
                r, steps = branch.rollout(folder, parent, info, ctx, frozen, view, action)
                traces = np.load(root/r["trace"])
                scores = labels.measured(traces, parent, tol, prior, r, lc, ctx)
                outcomes.append(dict(r, **scores))
                segments.extend(steps)
                first = traces[0]
            elif phase == "selection":
                _, first, _ = branch.segment(frozen, action, view)
                np.save(root/"rejected"/f'{key["episode_id"]}_{trial}_{action.action_id}.npy', first)
            else:
                continue
            stats = branch.measure(first, parent, ctx)
            loads = first[::branch.STRIDE, -6:]
            limits = branch.SIGN*np.array(branch.Bounds(**ctx[-1].base["example_limits"]))
            samples = np.stack([loads[:, 2], -loads[:, 2], np.linalg.norm(loads[:, :2], axis=1),
                                -loads[:, 5], loads[:, 5], np.linalg.norm(loads[:, 3:5], axis=1)], axis=1)
            screens.append(dict(info, action=action.action_id, allowed=c.allowed,
                                reasons="|".join(c.reasons), actual_ok=not stats["violations"],
                                grid_ok=bool(np.all(samples <= limits)), **stats))
    return screens, outcomes, segments


def select(states, outcomes, trials):
    index = defaultdict(dict)
    for r in outcomes:
        key = r["episode_id"], r["first"]
        if r["phase"] != "selection" or r["trial"] in index[key] or not np.isfinite(r["Y"]):
            raise ValueError("contaminated selection")
        index[key][r["trial"]] = r["Y"]
    rows = []
    for s in states:
        means = {}
        for action in filter(None, s["allowed"].split("|")):
            values = index.pop((s["episode_id"], action), {})
            if set(values) != set(trials):
                raise ValueError("incomplete trials")
            means[action] = fmean(values.values())
            rows.append(dict(s, action=action, mean_Y=means[action], sd_Y=stdev(values.values())))
        s["selected"] = min(means, key=lambda a: (-means[a], a)) if means else ""
    if index:
        raise ValueError("unexpected action")
    return rows


def run():
    with record_run("gate", CONFIG) as rec:
        cfg = rec.parameters
        (rec.path/"protocol.md").write_bytes(PROTOCOL.read_bytes())
        rec.event("registered", _sha256(PROTOCOL))
        jobs, states = freeze(rec)
        (rec.path/"rejected").mkdir()
        with ProcessPoolExecutor(max_workers=6) as pool:
            for phase, trials in (("selection", cfg["selection_trials"]), ("check", cfg["check_trials"])):
                screens, outcomes, segments = [], [], []
                for a, b, c in pool.map(simulate, [(j, trials, phase) for j in jobs]):
                    screens.extend(a)
                    outcomes.extend(b)
                    segments.extend(c)
                if len(outcomes) != sum(s["count"] for s in states)*len(trials):
                    raise ValueError("missing outcomes")
                save(rec.path/(phase+"_physical.csv"), screens)
                save(rec.path/(phase+"_segments.csv"), segments)
                if phase == "selection":
                    if len(screens) != 2640:
                        raise ValueError("incomplete screening denominator")
                    save(rec.path/"branch_outcomes.csv", outcomes)
                    save(rec.path/"action_means.csv", select(states, outcomes, trials))
                    save(rec.path/"selected.csv", states)
                    rec.event("choices_frozen", _sha256(rec.path/"selected.csv"))
                else:
                    save(rec.path/"check_outcomes.csv", outcomes)
                rec.summary[phase] = dict(first_segments=len(screens), allowed=len(outcomes),
                                          segments=len(segments))
        rec.summary.update(action_release=False, training=False, states=len(states))
    return rec.path


if __name__ == "__main__":
    print(run())
