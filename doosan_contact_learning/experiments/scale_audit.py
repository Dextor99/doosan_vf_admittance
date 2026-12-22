"""T23a: matched, offline-only perturbations of T22 fit families."""
import argparse
from concurrent.futures import ProcessPoolExecutor
from itertools import islice
import json
from math import sqrt
from xml.etree import ElementTree as ET

import mujoco as mj
import numpy as np

from contact_sim.snapshot import Snapshot, TrackingRun
from contact_sim.wrench import peg_loads
from policy.load_model import predict
from .peg_pilot import STAGES, FRAME, ACTIONS
from .records import ROOT, record_run, _write_json, _sha256
from .review import read, logs
from .split import write_rows

CONFIG = ROOT/"configs"/"scale_audit.json"


def save(path, rows):
    write_rows(path, list(rows[0]), rows)


def history(rec):
    legacy = ROOT.parent/"doosan_vf_admittance"
    archive = ROOT/"outputs"/"review"/rec.parameters["history"]
    expected = json.loads((archive/"summary.json").read_bytes())["historical_inputs"]
    if not all((legacy/name).is_file() for name in expected):
        rec.summary["legacy"] = "missing"
        return
    if any(_sha256(legacy/name) != sha for name, sha in expected.items()):
        raise ValueError("historical inputs changed")
    logs(rec, legacy)
    rows = [r for r in read(legacy/"results"/"offset_baseline_20261112.csv")
            if r["group"] == "baseline"]
    levels = []
    for key in ("fx_n", "fy_n", "fz_n", "mx_nm", "my_nm", "mz_nm"):
        values = np.unique(np.round([float(r[key]) for r in rows], 6))
        levels.append(dict(axis=key, levels=len(values),
                           min_gap=np.diff(values).min() if len(values)>1 else None))
    save(rec.path/"static_levels.csv", levels)
    rec.summary["legacy"] = "verified"


def inputs(cfg):
    source = ROOT/"outputs"/"peg_pilot"/cfg["source"]
    if _sha256(source/"manifest.json") != cfg["source_sha256"]:
        raise ValueError("wrong T22 source")
    hashes = json.loads((source/"manifest.json").read_bytes())["artifact_sha256"]
    def check(name):
        f = source/name
        if _sha256(f) != hashes[name]:
            raise ValueError(name)
        return f
    plan = json.loads(check("plan.json").read_bytes())
    groups = {g["episode_id"]:g for g in json.loads(check("split.json").read_bytes())["assignments"]}
    parents = {}
    for row in plan["episodes"]:
        eid = row["episode_id"]
        if groups[eid]["split_role"] != "model_fit":
            continue
        cell = (row["planned_stage"], row["sector"])
        if cell in parents:
            continue
        row["group_id"] = groups[eid]["group_id"]
        for name in ("model.xml", "trace.npy", "visible.json"):
            check(eid+"/"+name)
        parents[cell] = row
    if len(parents) != 12 or len({r["group_id"] for r in parents.values()}) != 12:
        raise ValueError("need one independent fitting parent per stage and sector")
    model = ROOT/"outputs"/"identify"/cfg["model"]/"model.json"
    if _sha256(model) != cfg["model_sha256"]:
        raise ValueError("wrong T23 version")
    return list(parents.values()), json.loads(model.read_bytes())


def snapshot(folder, row, cfg, profile, dt):
    mass, kp = cfg["profiles"][profile]
    kd = 2*cfg["damping_ratio"]*sqrt(mass*kp)
    root = ET.parse(folder/"model.xml").getroot()
    root.find("option").set("timestep", str(dt))
    root.find(".//geom[@name='peg']").set("mass", str(mass))
    for servo in root.findall("actuator/position"):
        servo.attrib.update(kp=str(kp), kv=str(kd))
    model = mj.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
    motion = dict(initial_center_world_m=row["initial"], target_center_world_m=row["target"],
                  seed=row["seed"], physics_dt_s=dt, control_dt_s=.02,
                  move_duration_s=.2, hold_duration_s=.2)
    run = TrackingRun(model, motion)
    prefix = list(islice(run.samples(contact_details=True), round(.3/dt)))
    if prefix[0]["penetration_m"] > 0:
        raise ValueError("initial penetration")
    return Snapshot.capture(run, row["episode_id"]), max(r["penetration_m"] for r in prefix)


def branch(snap, delta):
    run = snap.restore()
    start = run.step
    stride = round(.02/run.model.opt.timestep)
    offset = FRAME.vector_to_world(delta)
    def command(i):
        return offset*min(5, 1+(i-start)//stride)/5
    trace = []
    def collect(model, data, row):
        w = peg_loads(model, data)[3].task(FRAME)
        trace.append([*[row[a+"_m"] for a in "xyz"], row["penetration_m"],
                      *w.force, *w.moment, int(max(data.solver_niter))])
    for _ in run.samples(contact_details=True, command_offset=command, observe_solve=collect):
        pass
    t = np.array(trace)
    if not np.isfinite(t).all() or len(t) != 5*stride+1:
        raise ValueError("incomplete trace")
    return t


def menu(steps):
    yield "zero", 0., np.zeros(3)
    for mm in steps:
        for action in ACTIONS[1:]:
            yield action, mm, np.eye(3)["xyz".index(action[1])]*mm*.001*(1 if action[0]=="+" else -1)


def simulate(job):
    cfg, row, profile, dt, reverse, output = job
    eid = row["episode_id"]
    folder = ROOT/"outputs"/"peg_pilot"/cfg["source"]/eid
    snap, prefix_peak = snapshot(folder, row, cfg, profile, dt)
    actions = list(menu(cfg["steps_mm"]))
    order = list(reversed(actions)) if reverse else actions
    traces = {(a, mm):branch(snap, delta) for a, mm, delta in order}
    if profile == "base" and dt == .0005:
        t = traces[row["action"], .1 if row["action"] != "zero" else 0.]
        src = np.load(folder/"trace.npy")[600:]
        np.testing.assert_allclose(t[:, :10], src[:, [1,2,3,7,8,9,10,11,12,13]], atol=1e-12, rtol=0)
    name = f"{eid}_{profile}_{round(dt*1e6)}.npy"
    np.save(output/name, np.stack([traces[a, mm] for a, mm, _ in actions]))
    return name, prefix_peak


def weights():
    # Equal mean of filtered readings at 82..96 ms. Truncate before 0 ms.
    lag = np.arange(41,49)[:,None]-np.arange(49)
    return np.where(lag>=0, .4*.6**lag, 0.).mean(axis=0)


def noisy_order(signals, sigma, quantum, repeats, seed):
    """Paired force-norm ordering against zero. Exclude exact ties, count measured ties separately."""
    w = weights()
    reference = np.linalg.norm(w @ signals, axis=1)
    truth = reference[1:]-reference[0]
    valid = abs(truth)>1e-12
    rng = np.random.default_rng(seed)
    x = signals + rng.normal(0, sigma, (repeats, *signals.shape))
    if quantum:
        x = np.rint(x/quantum)*quantum
    measured = np.linalg.norm(w @ x, axis=-1)
    diff = (measured[:,1:]-measured[:, :1])[:,valid]
    return dict(comparisons=diff.size, correct=int(np.sum(diff* np.sign(truth[valid])>1e-12)),
                ties=int(np.sum(abs(diff)<=1e-12)), excluded=int(sum(~valid)))


def analyze(rec, parents, model, results):
    cfg = rec.parameters
    actions = list(menu(cfg["steps_mm"]))
    rows, noise, errors = [], [], []
    for parent in parents:
        eid = parent["episode_id"]
        stage = parent["planned_stage"]
        folder = ROOT/"outputs"/"peg_pilot"/cfg["source"]/eid
        view = json.loads((folder/"visible.json").read_bytes())
        for profile in cfg["profiles"]:
            key = dict(parent=eid, stage=stage, profile=profile)
            traces = []
            for dt in cfg["time_steps_s"]:
                name = f"{eid}_{profile}_{round(dt*1e6)}.npy"
                traces.append(np.load(rec.path/name))
            coarse, fine = traces
            for i, (a, mm, u) in enumerate(actions):
                t, h = coarse[i], fine[i]
                base = coarse[0]
                f = np.linalg.norm(t[:,4:7], axis=1)
                peak_h = np.linalg.norm(h[:,4:7], axis=1).max()
                delta = t[-1,4:10]-base[-1,4:10]
                rows.append(dict(**key, action=a, mm=mm,
                    prefix_penetration_m=max(results[f"{eid}_{profile}_{us}.npy"] for us in (500,250)),
                    penetration_m=max(t[:,3].max(), h[:,3].max()),
                    solver_max=max(t[:,10].max(), h[:,10].max()),
                    start_n=f[0], peak_n=f.max(), fine_peak_n=peak_h,
                    peak_gap_n=abs(f.max()-peak_h),
                    end_gap_n=np.linalg.norm(t[-1,4:7]-h[-1,4:7]),
                    response_mm=1e3*np.linalg.norm(t[-1,:3]-base[-1,:3]),
                    tracking_mm=1e3*np.linalg.norm(FRAME.point_to_task(t[-1,:3])
                        -FRAME.point_to_task(parent["target"])-u),
                    force_delta_n=np.linalg.norm(delta[:3]), moment_delta_nm=np.linalg.norm(delta[3:])))
                if profile == "base" and mm == .1:
                    for k in range(1,6):
                        effect = t[40*k,4:10]-base[40*k,4:10]
                        forecast = (predict(model,stage,20*k,view,u)
                                    -predict(model,stage,20*k,view,[0]*3))
                        residual = effect-forecast
                        errors.append(dict(**key, action=a, ms=k*20,
                            effect_n=np.linalg.norm(effect[:3]), error_n=np.linalg.norm(residual[:3]),
                            effect_nm=np.linalg.norm(effect[3:]), error_nm=np.linalg.norm(residual[3:])))
            for mm in cfg["steps_mm"]:
                idx = [i for i, (_, size, _) in enumerate(actions) if size in (0., mm)]
                signals = coarse[idx,:193:4,4:7]
                for sigma in cfg["noise_n"]:
                    for q in (0., cfg["quantum_n"]):
                        stats = noisy_order(signals,sigma,q,cfg["repeats"],[cfg["seed"],parent["seed"]])
                        noise.append(dict(**key, mm=mm, sigma_n=sigma, quantum_n=q, **stats))
    save(rec.path/"paired.csv", rows)
    save(rec.path/"noise.csv", noise)
    save(rec.path/"prediction.csv", errors)
    summary = []
    for profile in cfg["profiles"]:
        for stage in STAGES:
            for mm in cfg["steps_mm"]:
                part = [r for r in rows if (r["stage"], r["profile"],r["mm"])==(stage,profile,mm)]
                summary.append(dict(profile=profile,stage=stage,mm=mm,branches=len(part),
                    **{k:np.median([r[k] for r in part]) for k in
                       ("response_mm","tracking_mm","force_delta_n","moment_delta_nm","peak_n")},
                    max_peak_gap_n=max(r["peak_gap_n"] for r in part),
                    max_penetration_m=max(max(r["penetration_m"],r["prefix_penetration_m"]) for r in part)))
    save(rec.path/"scales.csv", summary)
    rec.summary.update(parents=len(parents), snapshots=len(results), branches=2*len(rows),
                       solver_max=max(r["solver_max"] for r in rows), scope="diagnostic_only")


def run(reverse=False):
    with record_run("scale_audit", CONFIG) as rec:
        cfg = rec.parameters
        parents, model = inputs(cfg)
        _write_json(rec.path/"parents.json", parents)
        rec.summary["reverse"] = reverse
        jobs = [(cfg,row,p,dt,reverse,rec.path) for row in parents for p in cfg["profiles"]
                for dt in cfg["time_steps_s"]]
        with ProcessPoolExecutor(max_workers=6) as pool:
            results = dict(pool.map(simulate, jobs))
        history(rec)
        analyze(rec, parents, model, results)
    return rec.path


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--reverse", action="store_true")
    print(run(parser.parse_args().reverse))
