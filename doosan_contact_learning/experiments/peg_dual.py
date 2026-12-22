"""T22 extension. Freeze parent identities once for all dynamics, time steps and branches."""
import argparse
from concurrent.futures import ProcessPoolExecutor
import json
from pathlib import Path
import shutil
from functools import partial
from math import sqrt

import numpy as np

from contact_sim.snapshot import Snapshot
from contact_sim.sensors import CHANNELS, Sensors, ticks
from contact_sim.wrench import peg_loads
from .decision_data import project
from .peg_pilot import ACTIONS, FRAME, ROLES, STAGES, W, coverage, design, freeze, simulate
from .records import ROOT, _sha256, _write_json, record_run
from .split import SCOPE, digest, write_rows

CONFIG = ROOT/"configs"/"peg_dual.json"


def save(path, rows):
    write_rows(path, list(dict.fromkeys(k for r in rows for k in r)), rows)


def preflight(rec):
    cfg = rec.parameters
    old = ROOT/"outputs"/"peg_pilot"/cfg["previous_run"]
    if _sha256(old/"manifest.json") != cfg["previous_manifest_sha256"]:
        raise ValueError("v1 archive changed")
    meta = json.loads((old/"manifest.json").read_bytes())
    if _sha256(old/"plan.json") != meta["artifact_sha256"]["plan.json"]:
        raise ValueError("v1 plan changed")
    prior = json.loads((old/"plan.json").read_bytes())["episodes"]
    plan = design(cfg)
    rows = plan["episodes"]
    collisions = []
    for field in (*SCOPE, "seed"):
        seen = {r[field]:r["episode_id"] for r in prior}
        for r in rows:
            if r[field] in seen:
                collisions.append(dict(field=field, previous=seen[r[field]], new=r["episode_id"]))
            seen[r[field]] = r["episode_id"]
    write_rows(rec.path/"overlap.csv", ["field","previous","new"], collisions)
    if collisions:
        raise ValueError("v1/v2 or within-plan overlap")
    for stage in STAGES:
        for role in ROLES:
            subset = [r for r in rows if r["locked_role"] == role and r["planned_stage"] == stage]
            counts = [sum(r["action"] == a for r in subset) for a in ACTIONS]
            if not min(counts) or len(set(counts)) != 1:
                raise ValueError("unbalanced actions")
    coarse, fine = cfg["time_steps_s"]
    if coarse != cfg["physics_dt_s"] or fine*2 != coarse or coarse != .0005:
        raise ValueError("expected 500/250 us comparison")
    groups = freeze(rec,plan)
    rec.summary.update(plan_digest=digest(plan), independent_parents=len(rows),
                       previous_parents=len(prior), shared_entities=0)
    return rows, groups


class Audit:
    def __init__(self):
        self.snap = None
        self.contacts = []
        self.iterations = []

    def __call__(self, run, row, start):
        self.contacts.append(row["contacts"])
        self.iterations.append(int(max(run.data.solver_niter)))
        if row["step"] == start-1:
            self.snap = Snapshot.capture(run)


def replay(snap, delta):
    run = snap.restore()
    start = run.step
    stride = ticks(.02, run.model.opt.timestep)
    action = FRAME.vector_to_world(delta)
    sensors = Sensors(run)
    trace, decision = [], {}
    def observe(model, data, row):
        sensors(model, data, row)
        if row["step"] == start:
            decision.update(sensors.observation())
        load = peg_loads(model, data)[3].task(FRAME)
        trace.append([*load.force, *load.moment])
    def shift(i):
        return action*min(5,1+(i-start)//stride)/5
    for _ in run.samples(command_offset=shift, observe_solve=observe):
        pass
    return np.asarray(trace), decision


def windows(w, stride, dt):
    """Right-closed means match T23a. Euler impulses use the left solve."""
    if (w.shape != (5*stride+1,6) or not np.isfinite(w).all()
            or not np.isclose(stride*dt,.02,rtol=0,atol=1e-12)):
        raise ValueError("bad action trace")
    return (w[stride::stride], w[1:].reshape(5,stride,6).mean(axis=1),
            dt*w[:-1].reshape(5,stride,6).sum(axis=1))


def labels(w, zero, stride, dt, contact):
    point, mean, impulse = windows(w,stride,dt)
    zpoint, zmean, _ = windows(zero,stride,dt)
    targets = []
    for i in range(5):
        a,b = i*stride,(i+1)*stride
        item = dict(ms=(i+1)*20, switches=int(np.count_nonzero(np.diff(contact[a:b+1]))),
                    contact_fraction=float(contact[a:b].mean()))
        for prefix, vector in (("point",point[i]),("mean",mean[i]),("impulse",impulse[i]),
                               ("zero_point",zpoint[i]),("zero_mean",zmean[i])):
            item.update({prefix+"_"+k:v for k,v in zip(W,vector)})
        for name,v in zip((*W,"force_n","moment_nm"),(*w.T,np.linalg.norm(w[:,:3],axis=1),
                                                    np.linalg.norm(w[:,3:],axis=1))):
            j = a+int(np.argmax(abs(v[a:b+1])))
            item["peak_"+name] = v[j]
            item["peak_index_"+name] = j
        item["force_norm_impulse_ns"] = dt*np.linalg.norm(w[a:b,:3],axis=1).sum()
        item["lateral_impulse_ns"] = dt*np.linalg.norm(w[a:b,:2],axis=1).sum()
        targets.append(item)
    return targets


def check_run(folder, audit, cfg, r, result, replay_full):
    dt = cfg["physics_dt_s"]
    step, stride = result["decision_step"], ticks(.02,dt)
    trace = np.load(folder/"trace.npy")
    if not np.isfinite(trace).all() or not np.array_equal(trace[:,0],np.arange(step+5*stride+1)):
        raise ValueError("incomplete trace")
    w = trace[step:,-6:]
    expected = np.asarray(r["target"])+np.minimum(5,1+np.arange(len(w))//stride)[:,None]*FRAME.vector_to_world(r["delta"])/5
    np.testing.assert_allclose(trace[step:,4:7],expected,rtol=0,atol=1e-14)
    log = json.loads((folder/"sensors.json").read_bytes())
    streams = {k:[x["message"] for x in log["arrivals"] if x["message"]["channel"]==k]
               for k in CHANNELS}
    view = project(streams,step,dt,cfg["sensors"])
    if view != json.loads((folder/"visible.json").read_bytes()):
        raise ValueError("arrival stream projection differs")
    zero, decision = replay(audit.snap,[0.,0.,0.])
    if decision != log["decision"]:
        raise ValueError("future action changed observation")
    if replay_full:
        repeated, observed = replay(audit.snap,r["delta"])
        if observed != decision or not np.array_equal(repeated,w):
            raise ValueError("snapshot replay failed")
    if r["action"] == "zero" and not np.array_equal(zero,w):
        raise ValueError("zero control changed")
    contact = np.array(audit.contacts[step:])>0
    np.save(folder/"zero.npy",zero)
    np.save(folder/"contacts.npy",np.column_stack((audit.contacts,audit.iterations)))
    wrist = np.mean([v["wrench"][:3] for v in view["wrist"]["values"]],axis=0)
    result.update(max_penetration_m=trace[:,7].max(), solver_max=max(audit.iterations),
                  switches=int(np.count_nonzero(np.diff(contact))), replay_full=replay_full,
                  unload=int(result["preload_n"]>=cfg["contact_n"] and wrist @ r["delta"]>0),
                  drop_n=float(np.linalg.norm(w[0,:3])-np.linalg.norm(w[-1,:3])))
    return labels(w,zero,stride,dt,contact)


def collect_one(job):
    cfg,r,group,profile,dt,root,replay_full = job
    mass,kp = cfg["profiles"][profile]
    kd = 2*cfg["damping_ratio"]*sqrt(mass*kp)
    settings = dict(cfg,physics_dt_s=dt,motion=dict(cfg["motion"],mass_kg=mass,kp_n_m=kp,kd_ns_m=kd))
    variant = f"{profile}_{round(dt*1e6)}"
    folder = root/variant/r["episode_id"]
    folder.mkdir(parents=True)
    index = dict(episode_id=r["episode_id"], group_id=group["group_id"],
                 split_role=group["split_role"], variant=variant)
    row = {k:v for k,v in r.items() if k not in ("initial","target","locked_role","delta")}
    row.update(index, mass_kg=mass,kp_n_m=kp,kd_ns_m=kd,dt_s=dt,
               **dict(zip(("dx_m","dy_m","dz_m"),r["delta"])))
    audit = Audit()
    targets = []
    try:
        row.update(simulate(settings,r,folder,audit=audit))
        if row["status"] == "ok":
            targets = check_run(folder,audit,settings,r,row,replay_full)
    except RuntimeError as exc:
        row.update(status="solver_failure",error=str(exc))
    _write_json(folder/"status.json",row)
    return row,[dict(index,**t) for t in targets]


def check_partial(path, rec):
    meta = json.loads((path/"manifest.json").read_bytes())
    current = json.loads((rec.path/"manifest.json").read_bytes())
    if (meta["stage"] != "peg_dual" or meta["status"] not in ("running","failed")
            or any(meta[k] != current[k] for k in ("config_sha256","dependencies","python"))
            or _sha256(path/"plan.json") != _sha256(rec.path/"plan.json")
            or any(json.loads((path/"split.json").read_bytes())[k] !=
                   json.loads((rec.path/"split.json").read_bytes())[k]
                   for k in ("assignments","input_sha256","split_id"))):
        raise ValueError("incompatible partial run")
    for name, value in meta["source_sha256"].items():
        # First V2 collector, before adding this restart wrapper.
        if (name == "experiments/peg_dual.py" and
                value == "8eaf7957a53b6a2aba2d056a21d1a59d6c264073be31160ede95817375c69d4a"):
            continue
        if current["source_sha256"].get(name) != value:
            raise ValueError(f"collector source differs: {name}")
    rec.summary.update(resumed_from=path.name, prior_manifest_sha256=_sha256(path/"manifest.json"))


def resume_one(job, source):
    cfg,r,group,profile,dt,root,full = job
    variant = f"{profile}_{round(dt*1e6)}"
    eid = r["episode_id"]
    old = source/variant/eid
    files = ("model.xml","status.json","trace.npy","zero.npy","contacts.npy","sensors.json","visible.json")
    if not all((old/name).is_file() for name in files):
        return collect_one(job)
    row = json.loads((old/"status.json").read_bytes())
    if row["status"] != "ok":
        return collect_one(job)
    index = dict(episode_id=eid,group_id=group["group_id"],split_role=group["split_role"],variant=variant)
    step, stride = ticks(cfg["decision_s"],dt),ticks(.02,dt)
    if (any(row[k]!=v for k,v in index.items()) or row["dt_s"] != dt or row["decision_step"] != step
            or row["replay_full"] != full or row["action"] != r["action"]):
        raise ValueError("partial row mismatch")
    trace = np.load(old/"trace.npy")
    contacts = np.load(old/"contacts.npy")
    if (trace.shape != (step+5*stride+1,14) or not np.isfinite(trace).all()
            or not np.array_equal(trace[:,0],np.arange(len(trace))) or contacts.shape != (len(trace),2)):
        raise ValueError("partial trace mismatch")
    log = json.loads((old/"sensors.json").read_bytes())
    streams = {k:[x["message"] for x in log["arrivals"] if x["message"]["channel"]==k]
               for k in CHANNELS}
    if project(streams,step,dt,cfg["sensors"]) != json.loads((old/"visible.json").read_bytes()):
        raise ValueError("partial projection mismatch")
    items = labels(trace[step:,-6:],np.load(old/"zero.npy"),stride,dt,contacts[step:,0]>0)
    dest = root/variant/eid
    dest.mkdir(parents=True)
    for name in files:
        shutil.copyfile(old/name,dest/name)
    return row,[dict(index,**t) for t in items]


def run(plan_only=False, resume=None):
    with record_run("peg_dual",CONFIG) as rec:
        cfg = rec.parameters
        parents,groups = preflight(rec)
        rec.summary["plan_only"] = plan_only
        if not plan_only:
            jobs, seen = [],set()
            for r in parents:
                key = r["planned_stage"],r["locked_role"]
                replay_full = key not in seen and r["action"] != "zero"
                if replay_full:
                    seen.add(key)
                for profile in cfg["profiles"]:
                    for dt in cfg["time_steps_s"]:
                        jobs.append((cfg,r,groups[r["episode_id"]],profile,dt,rec.path,replay_full))
            worker = collect_one
            if resume:
                check_partial(resume,rec)
                worker = partial(resume_one, source=resume)
            rows,targets = [],[]
            with ProcessPoolExecutor(max_workers=8) as pool:
                for row,items in pool.map(worker,jobs):
                    rows.append(row)
                    targets.extend(items)
                    rec.event(row["status"], row["episode_id"]+"/"+row["variant"])
            save(rec.path/"trajectory_manifest.csv",rows)
            save(rec.path/"targets.csv",targets)
            table = []
            for variant in sorted({r["variant"] for r in rows}):
                part = [r for r in rows if r["variant"]==variant]
                table.extend(dict(variant=variant,**x) for x in coverage(part,cfg))
            save(rec.path/"coverage.csv",table)
            valid = [r for r in rows if r["status"]=="ok"]
            rec.summary.update(trajectories=len(rows), valid=len(valid), targets=len(targets),
                full_replays=sum(r["replay_full"] for r in valid),
                solver_max=max(r["solver_max"] for r in valid),
                max_penetration_m=max(r["max_penetration_m"] for r in valid),
                with_switches=sum(r["switches"]>0 for r in valid))
    return rec.path


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--plan-only",action="store_true")
    parser.add_argument("--resume",type=Path)
    args = parser.parse_args()
    print(run(args.plan_only,args.resume))
