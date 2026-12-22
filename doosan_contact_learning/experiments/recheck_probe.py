"""One-factor probes. Rebuild prefix, intersect menus and keep trial 5 unchanged."""
from concurrent.futures import ProcessPoolExecutor
from copy import deepcopy
import json

import numpy as np

from contact_sim.sensors import Sensors
from contact_sim.snapshot import Snapshot
from . import branch, labels, matching
from .peg_dual import save
from .peg_pilot import build_run
from .recheck import archive, inputs, rows
from .records import ROOT, record_run

CONFIG = ROOT/"configs"/"recheck_probe.json"


def prefix(folder, parent, settings, cfg, factor, ctx):
    scale = 2 if factor == "half_dt" else 1
    model = dict(parent)
    if factor == "half_pitch":
        model["clamp_rad"] += np.pi/32
    run, start, _ = build_run(dict(settings, physics_dt_s=branch.DT/scale), model, folder,
                              segments=64 if factor == "segments64" else 32)
    sensors_cfg = deepcopy(settings["sensors"])
    if factor == "noise_seed":
        run.cfg["seed"] += 200000
    if parent["kind"] == "vision":
        sensors_cfg["vision"]["registration_m"][0] = parent["side"]*cfg["registration_x_m"]
    forces = branch.disturbance(ctx[0], parent["seed"], 5)
    if parent["kind"] == "history":
        lo, hi = cfg["pulse_steps"]
        forces[lo:hi] = parent["pulse_n"]
    run.forces_n = np.repeat(forces, scale, axis=0)
    sensors = Sensors(run, sensors_cfg)
    history = []
    for row in run.samples(observe_solve=sensors, contact_details=True):
        history.append([row[k] for k in ("depth_m", "x_m", "y_m", "penetration_m")])
        if row["step"] == start-1:
            snap = Snapshot.capture(run)
        if row["step"] == start:
            break
    h = np.asarray(history)
    prior = labels.fit(h[:, 0], h[:, 1:3], h[:, 3], parent, ctx[0]["fit_tolerance_m"]).max()
    return snap, branch.visible(sensors), prior


def score(folder, snap, view, prior, action, parent, ctx, lc, factor):
    traces, actions = [], []
    limits = branch.SIGN*np.array(branch.Bounds(**ctx[-1].base["example_limits"]))
    stop = "horizon"
    for i in range(4):
        actions.append(action.action_id)
        snap, trace, view = branch.segment(snap, action, view)
        traces.append(trace)
        x, y, z, l, m, n = trace[:, -6:].T
        peak = np.stack([z, -z, np.hypot(x, y), -n, n, np.hypot(l, m)], axis=1).max(axis=0)
        if i == 0:
            first_peak = peak[-1]
        if np.any(peak > limits):
            stop = "load_violation"
            break
        if i == 3:
            break
        if view is None:
            stop = "invalid_observation"
            break
        decision = branch.decide(view, ctx)
        if factor == "G":
            decision = branch.rank("G", decision.result, "peg", view, ctx[2], ctx[-1].base["example_limits"])
        if not decision.choice:
            stop = "empty"
            break
        action = next(c.action for c in decision.result.allowed if c.action.action_id == decision.choice)
    np.save(folder/(actions[0]+".npy"), np.stack(traces))
    left = np.vstack([t[:-1] for t in traces])
    data = np.vstack([left, traces[-1][-1]])
    fit = labels.fit(data[:, 2], data[:, 4:6], data[:, 3], parent, ctx[0]["fit_tolerance_m"])
    result = labels.label(dict(lc, dt_s=.1/(len(traces[0])-1)), history_best_m=prior,
                          fit_m=fit, depth_m=data[:, 2], lateral_n=np.hypot(left[:, 10], left[:, 11]),
                          bending_nm=np.hypot(left[:, 13], left[:, 14]), stop=stop,
                          violation=stop == "load_violation")
    return result["Y"], stop, first_peak, "|".join(actions)


def probe(job):
    parent, settings, cfg, factor, root, ctx, lc, original = job
    eid = parent["episode_id"]
    folder = root/factor/eid
    folder.mkdir(parents=True)
    snap, view, prior = prefix(folder, parent, settings, cfg, factor, ctx)
    allowed = {c.action.action_id: c.action for c in branch.decide(view, ctx).result.allowed}
    row = dict(episode_id=eid, factor=factor, allowed="|".join(sorted(allowed)))
    for key, name in (("advance", "advance_1_zero"), ("retreat", "retreat")):
        if name not in allowed:
            continue
        value, stop, peak, actions = score(folder, snap, view, prior, allowed[name], parent, ctx, lc, factor)
        row.update({key:value, key+"_exit":stop, key+"_peak":peak, key+"_actions":actions})
        if factor == "original":
            np.testing.assert_array_equal(np.load(folder/(name+".npy")), np.load(original/eid/f"5_{name}.npy"))
    if "advance" in row and "retreat" in row:
        row["gap"] = row["advance"]-row["retreat"]
    return row


def run():
    with record_run("recheck_probe", CONFIG) as rec:
        cfg = rec.parameters
        path = ROOT/"outputs"/"recheck"/cfg["source"]
        base = inputs(archive(path, cfg["source_hash"], "recheck")["parameters"])[1]
        if cfg["trial"] != 5 or cfg["training"] or cfg["action_release"]:
            raise ValueError("invalid probe")
        src = ROOT/"outputs"/"matching"/base["matching_run"]
        mc = archive(src, base["matching_sha256"], "matching")["parameters"]
        settings = matching.inputs(mc)[0]
        plan = json.loads((src/"plan.json").read_bytes())["episodes"]
        bc = json.loads(branch.checked(branch.CONFIG, base["branch_sha256"]).read_bytes())
        ctx = branch.inputs(dict(bc, seed=base["seed"]))[-1]
        lc = json.loads(branch.checked(labels.CONFIG, base["labels_sha256"]).read_bytes())
        jobs = [(plan[i], settings, mc, f, rec.path, ctx, lc, path)
                for i in cfg["cases"] for f in cfg["factors"]]
        with ProcessPoolExecutor(max_workers=6) as pool:
            data = list(pool.map(probe, jobs))
        expected = {(r["episode_id"], r["first"]): float(r["Y"]) for r in rows(path/"outcomes.csv")
                    if r["trial"] == "5"}
        for r in data:
            if r["factor"] == "original":
                for k, name in (("advance", "advance_1_zero"), ("retreat", "retreat")):
                    if abs(r[k]-expected[r["episode_id"], name]) > 1e-12:
                        raise ValueError("nominal score mismatch")
        save(rec.path/"probes.csv", data)
        rec.summary.update(cases=len(data), comparable=sum("gap" in r for r in data),
                           training=False, action_release=False)
    return rec.path


if __name__ == "__main__":
    print(run())
