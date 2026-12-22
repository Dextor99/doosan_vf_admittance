"""T29: paired, diagnostic-only MuJoCo branches with frozen B2 continuation."""
import argparse
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict
import json

import numpy as np

from contact_sim.sensors import CHANNELS, Sensors
from contact_sim.snapshot import Snapshot
from contact_sim.wrench import peg_loads
from policy.baselines import rank
from policy.candidates import propose, screen
from policy.envelope import Bounds
from . import baselines, candidates
from .decision_data import project
from .identify import checked
from .peak_calibrate import SIGN, peaks
from .peak_data import read
from .peg_dual import Audit, save
from .peg_pilot import FRAME, simulate
from .records import ROOT, _sha256, _write_json, record_run

CONFIG = ROOT/"configs"/"branch.json"
DT, START, STEPS, STRIDE = .00025, 1200, 400, 80
COLUMNS = ("step", "contacts", "depth_m", "penetration_m", "x_m", "y_m", "z_m",
           "cmd_x_m", "cmd_y_m", "cmd_z_m", "fx_n", "fy_n", "fz_n", "mx_nm", "my_nm", "mz_nm")


def inputs(cfg):
    ids = cfg["common"]+cfg["recheck"]
    if (cfg["action_release"] is not False or cfg["training"] is not False
            or cfg["segment_ms"] != 100 or cfg["max_segments"] != 4
            or not cfg["common"] or not cfg["recheck"] or len(set(ids)) != len(ids)
            or not 0 < cfg["lateral_force_n"] < .1 or not 0 <= cfg["fit_tolerance_m"] < .0005):
        raise ValueError("invalid offline branch protocol")
    for name in ("baselines", "candidates", "load_model", "envelope"):
        checked(ROOT/"policy"/(name+".py"), cfg["policy_sha256"][name])
    analytic = json.loads(checked(baselines.CONFIG, cfg["analytic_sha256"]).read_bytes())
    menu = json.loads(checked(candidates.CONFIG, analytic["candidates_sha256"]).read_bytes())
    jobs, meta, peg = candidates.inputs(menu)
    return jobs, meta, (cfg, menu, analytic, peg)


def disturbance(cfg, seed, trial):
    """Absolute physics index in world coordinates, independent of actions and exits."""
    rng = np.random.default_rng([cfg["seed"], seed, trial])
    angle = rng.uniform(0, 2*np.pi, cfg["max_segments"]*STEPS//STRIDE)
    xy = cfg["lateral_force_n"]*np.column_stack((np.cos(angle), np.sin(angle)))
    forces = np.zeros((START+len(angle)*STRIDE, 3))
    forces[START:, :2] = np.repeat(xy, STRIDE, axis=0)
    return forces


def decide(view, context):
    _, menu, analytic, peg = context
    result = screen("peg", menu, view, propose("peg", menu), peg)
    return rank("B2", result, "peg", view, analytic, peg.base["example_limits"])


def visible(sensors):
    log = sensors.observation()
    if any(log[k]["status"] != "ok" for k in CHANNELS):
        return None
    return project({k: log[k]["frames"] for k in CHANNELS}, log["step"], sensors.dt,
                   sensors.cfg, selected=True)


def segment(snap, action, view):
    """Save integration state before the terminal forward solve consumes sensor tick N."""
    run = snap.restore()
    start = run.step
    dt = run.model.opt.timestep
    stride = round(.02/dt)
    if dt not in (DT, DT/2):
        raise ValueError("unsupported branch clock")
    end = start+5*stride
    run.cfg["hold_duration_s"] = end*dt-run.cfg["move_duration_s"]
    sensors = Sensors(run)
    previous = np.array(run.records.get("offset_world_m", [0., 0., 0.]))
    change = FRAME.vector_to_world(action.delta[:3])
    rows = []

    def observe(model, data, row):
        sensors(model, data, row)
        i = row["step"]
        if i == start and visible(sensors) != view:
            raise ValueError("decision input changed on restore")
        w = peg_loads(model, data)[3].task(FRAME)
        rows.append([row[k] for k in COLUMNS[:10]]+[*w.force, *w.moment])

    def offset(i):
        return previous + change*(1+(i-start)//stride)/5

    boundary = None
    for row in run.samples(command_offset=offset, observe_solve=observe, contact_details=True):
        if row["step"] == end-1:
            run.records["offset_world_m"] = (previous+change).tolist()
            boundary = Snapshot.capture(run, action.action_id)
    trace = np.asarray(rows)
    if (boundary is None or trace.shape != (5*stride+1, len(COLUMNS)) or not np.isfinite(trace).all()
            or not np.array_equal(trace[:, 0], np.arange(start, end+1))):
        raise ValueError("invalid segment")
    return boundary, trace, visible(sensors)


def measure(trace, parent, context):
    cfg, _, _, peg = context
    depth, penetration = trace[:, 2], trace[:, 3]
    available = parent["bore_radius_m"]-parent["peg_radius_m"]+np.maximum(parent["chamfer_m"]-depth, 0.)
    excess = np.hypot(trace[:, 4], trace[:, 5])-available
    tol = cfg["fit_tolerance_m"]
    valid = (depth > 0) & (excess <= tol) & (penetration <= tol)
    best = np.where(valid, depth, 0.)
    w = trace[:, -6:]
    peak = peaks(w)[0].max(axis=0)
    limits = SIGN*np.array(Bounds(**peg.base["example_limits"]))
    violations = [k for k, hit in zip(Bounds._fields, peak > limits) if hit]
    return dict(start_depth_m=depth[0], end_depth_m=depth[-1], start_fit_m=best[0],
                best_fit_m=best.max(), end_fit_m=best[-1], penetration_m=penetration.max(),
                lateral_impulse_ns=np.linalg.norm(w[:-1, :2], axis=1).sum()*DT,
                retreat_m=np.maximum(-np.diff(depth), 0.).sum(),
                contact_steps=int(np.count_nonzero(trace[:-1, 1])),
                violations="|".join(violations), **dict(zip(Bounds._fields, SIGN*peak)))


def prepare(job, meta, context, folder):
    settings, parent, group, _, data = job
    eid = parent["episode_id"]
    folder.mkdir()
    audit = Audit()
    status = simulate(settings, parent, folder, audit=audit)
    view = read(data, meta, eid+"/visible.json")
    if (status["status"] != "ok" or status["decision_step"] != START
            or json.loads((folder/"visible.json").read_bytes()) != view
            or group["split_role"] != "diagnostic" or settings["physics_dt_s"] != DT):
        raise ValueError("failed to rebuild diagnostic parent")
    audit.snap.save(folder/"initial.npz")
    decision = decide(view, context)
    _write_json(folder/"frozen.json", asdict(decision))
    return decision


def rollout(folder, parent, key, context, snap, view, first):
    name = f'{key["trial"]}_{first.action_id}'
    step_rows, traces, views = [], [], [view]
    current = first
    exit_reason = "horizon"
    for n in range(1, context[0]["max_segments"]+1):
        snap, trace, view = segment(snap, current, view)
        if traces and not np.array_equal(trace[0, 2:7], traces[-1][-1, 2:7]):
            raise ValueError("discontinuous state")
        stats = measure(trace, parent, context)
        step_rows.append(dict(key, first=first.action_id, segment=n, action=current.action_id, **stats))
        traces.append(trace)
        views.append(view)
        if n == 1:
            snap.save(folder/(name+"_first.npz"))
        if stats["violations"]:
            exit_reason = "load_violation"
            break
        if n == context[0]["max_segments"]:
            break
        if view is None:
            exit_reason = "invalid_observation"
            break
        decision = decide(view, context)
        if not decision.choice:
            exit_reason = "empty"
            break
        current = next(c.action for c in decision.result.allowed if c.action.action_id == decision.choice)
    np.save(folder/(name+".npy"), np.stack(traces))
    _write_json(folder/(name+".json"), views)
    first_row, last = step_rows[0], step_rows[-1]
    p0 = first_row["start_fit_m"]
    result = dict(key, first=first.action_id, segments=len(step_rows), exit=exit_reason,
                  trace=folder.name+"/"+name+".npy", first_ok=not first_row["violations"],
                  initial_depth_m=first_row["start_depth_m"], first_depth_m=first_row["end_depth_m"],
                  final_depth_m=last["end_depth_m"], initial_fit_m=p0, first_best_m=first_row["best_fit_m"],
                  best_fit_m=max(r["best_fit_m"] for r in step_rows), final_fit_m=last["end_fit_m"],
                  lateral_impulse_ns=sum(r["lateral_impulse_ns"] for r in step_rows),
                  retreat_m=sum(r["retreat_m"] for r in step_rows),
                  bending_max_nm=max(r["bending_max_nm"] for r in step_rows))
    return result, step_rows


def family(args):
    job, context, root, key, phase = args
    _, parent, _, _, _ = job
    folder = root/parent["episode_id"]
    view = json.loads((folder/"visible.json").read_bytes())
    decision = decide(view, context)
    if json.loads(json.dumps(asdict(decision))) != json.loads((folder/"frozen.json").read_bytes()):
        raise ValueError("B2 drift")
    branches, segments = [], []
    if not decision.choice:
        return branches, segments
    source = Snapshot.load(folder/"initial.npz")
    for trial in context[0][phase]:
        run = source.restore()
        run.forces_n = disturbance(context[0], parent["seed"], trial)
        np.save(folder/f"forces_{trial}.npy", run.forces_n)
        snap = Snapshot.capture(run, parent["episode_id"])
        pair = []
        for c in decision.result.allowed:
            result, steps = rollout(folder, parent, dict(key, phase=phase, trial=trial),
                                    context, snap, view, c.action)
            pair.append(result)
            segments.extend(steps)
        ref = next(r for r in pair if r["first"] == decision.choice)
        for r in pair:
            for field in ("first_depth_m", "final_depth_m", "best_fit_m", "lateral_impulse_ns",
                          "retreat_m", "bending_max_nm"):
                r["vs_b2_"+field] = r[field]-ref[field]
        branches.extend(pair)
    return branches, segments


def run(pilot=False):
    with record_run("branch", CONFIG) as rec:
        cfg = rec.parameters
        jobs, meta, context = inputs(cfg)
        if pilot:
            jobs = [j for j in jobs if j[1]["episode_id"] == cfg["pilot_episode"]]
        if len(jobs) != (1 if pilot else 42):
            raise ValueError("missing families")
        states, work, branches, segments = [], [], [], []
        for job in jobs:
            eid = job[1]["episode_id"]
            key = dict(schema_version=1, run_id=rec.path.name, task_id="peg", episode_id=eid,
                       group_id=job[2]["group_id"], split_role="diagnostic", action_release=False,
                       source_run_id=context[1]["diagnostic_run"], frame="peg_task",
                       reference_point="peg_upper_end")
            d = prepare(job, meta, context, rec.path/eid)
            key.update(b2=d.choice, modes="|".join(d.result.modes))
            states.append(dict(key, status=d.status, allowed="|".join(c.action.action_id for c in d.result.allowed),
                               count=len(d.result.allowed)))
            work.append((job, context, rec.path, key))
        save(rec.path/"states.csv", states)
        rec.event("frozen", _sha256(rec.path/"states.csv"))
        for phase in ("common", "recheck"):
            tasks = [(*w, phase) for w in work]
            with ProcessPoolExecutor(max_workers=min(6, len(tasks))) as pool:
                for results, steps in pool.map(family, tasks):
                    branches.extend(results)
                    segments.extend(steps)
            rec.event(phase, str(len(branches)))
        if len(branches) != sum(r["count"] for r in states)*(len(cfg["common"])+len(cfg["recheck"])):
            raise ValueError("incomplete pairs")
        save(rec.path/"branches.csv", branches)
        save(rec.path/"segments.csv", segments)
        rec.summary.update(pilot=pilot, families=len(states), status=dict(Counter(r["status"] for r in states)),
                           branches=len(branches), segments=len(segments), columns=COLUMNS,
                           exits=dict(Counter(r["exit"] for r in branches)),
                           first_violations=sum(not r["first_ok"] for r in branches),
                           action_release=False, training=False)
    return rec.path


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--pilot", action="store_true")
    print(run(parser.parse_args().pilot))
