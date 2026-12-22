"""T25c. Freeze R2 parents, validate the proposed peg menu offline only."""
import argparse
from concurrent.futures import ProcessPoolExecutor
import json
import numpy as np

from contact_sim.fixture import CLEARANCE
from contact_sim.sensors import Sensors, CHANNELS
from contact_sim.wrench import peg_loads
from policy.action_domain import basic, menu, support
from policy.load_model import predict, TIMES, BLOCKS
from . import envelope
from .calibration_data import independent
from .decision_data import project
from .identify import checked
from .peg_dual import Audit, save, windows
from .peg_pilot import FRAME, classify, design, simulate
from .records import ROOT, record_run, _sha256, _write_json
from .split import partition, report

CONFIG = ROOT/"configs"/"action_domain.json"


def register(cfg, source, previous):
    if cfg["action_release"] is not False or abs(cfg["clearance_m"]-CLEARANCE) > 1e-15:
        raise ValueError("expected offline nominal clearance")
    counts = cfg["counts"]
    n = cfg["diagnostic_per_mode"]
    if any(type(k) is not int or k < 1 for k in (*counts.values(), n)):
        raise ValueError("invalid family counts")
    plan = design(dict(source.cfg, seed=cfg["seed"], split_id=cfg["split_id"],
                       counts=dict(counts, validation=counts["validation"]+n)))
    rows = [r for r in plan["episodes"] if r["planned_stage"] != "approach"]
    plan["episodes"] = rows
    for mode in ("mouth", "inside"):
        val = [r for r in rows if r["planned_stage"] == mode and r["locked_role"] == "validation"]
        for r in val[counts["validation"]:]:
            r["locked_role"] = "diagnostic"
    for r in rows:
        r.update(action="zero", delta=[0., 0., 0.])
    independent(rows, previous)
    groups, conflicts = partition(plan)
    if (conflicts or len({g["group_id"] for g in groups}) != len(rows)
            or {g["episode_id"]: g["split_role"] for g in groups}
            != {r["episode_id"]: r["locked_role"] for r in rows}):
        raise ValueError("R2 split conflict")
    return plan, groups


def inputs(cfg):
    base = json.loads(checked(envelope.CONFIG, cfg["t25_sha256"]).read_bytes())
    _, scope, model, _, source, _, read = envelope.frozen_inputs(base)
    old = ROOT/"outputs"/"peg_pilot"/source.cfg["previous_run"]
    meta = json.loads(checked(old/"manifest.json", source.cfg["previous_manifest_sha256"]).read_bytes())
    v1 = json.loads(checked(old/"plan.json", meta["artifact_sha256"]["plan.json"]).read_bytes())
    previous = v1["episodes"] + source.read("plan.json")["episodes"] + read("plan.json")["episodes"]
    plan, groups = register(cfg, source, previous)
    return scope, model, source, plan, groups


def actions(cfg, scope):
    deltas = basic(scope["step_m"])
    mapping = {}
    for name, delta in menu(cfg).items():
        alias = support(scope, scope["modes"], delta).source_action or name
        mapping[alias] = name
        deltas.setdefault(alias, delta)
    if len(deltas) != 16 or len(mapping) != 11:
        raise ValueError("unexpected frozen menu overlap")
    return deltas, mapping


def branch(snap, delta, cfg):
    run = snap.restore()
    start = run.step
    sensors = Sensors(run)
    rows, decision = [], {}
    offset = FRAME.vector_to_world(delta)

    def observe(model, data, row):
        sensors(model, data, row)
        if row["step"] == start:
            decision.update(sensors.observation())
        w = peg_loads(model, data)[3].task(FRAME)
        rows.append([row["step"], row["contacts"], *[row[a+"_m"] for a in "xyz"],
                     *w.force, *w.moment])

    def shift(i):
        return offset*min(5, 1+(i-start)//80)/5

    for _ in run.samples(command_offset=shift, observe_solve=observe):
        pass
    trace = np.asarray(rows)
    if (not np.isfinite(trace).all() or not np.array_equal(trace[:, 0], np.arange(start, start+401))):
        raise ValueError("incomplete branch")
    end = sensors.observation()
    frames = {k: end[k]["frames"] for k in CHANNELS}
    visible = project(frames, start+400, .00025, cfg["sensors"], selected=True)
    return trace, decision, classify(visible, cfg)[0]


def collect(job):
    cfg, r, group, deltas, path = job
    if (group["split_role"] != "validation" or r["locked_role"] != "validation"
            or r["episode_id"] != group["episode_id"]):
        raise ValueError("validation only")
    return collect_family(*job)


def collect_family(cfg, r, group, deltas, path):
    """Common physical rollout after the caller verifies the frozen role."""
    folder = path/r["episode_id"]
    folder.mkdir()
    audit = Audit()
    status = simulate(cfg, r, folder, audit=audit)
    _write_json(folder/"status.json", status)
    if status["status"] != "ok":
        raise ValueError(status)
    start = status["decision_step"]
    baseline = np.load(folder/"trace.npy")[start:]
    decision = json.loads((folder/"sensors.json").read_bytes())["decision"]
    view = json.loads((folder/"visible.json").read_bytes())
    modes, preload = classify(view, cfg)
    wrist = np.mean([v["wrench"][:3] for v in view["wrist"]["values"]], axis=0)
    records = []
    for name, delta in deltas.items():
        trace, observed, terminal = branch(audit.snap, delta, cfg)
        if decision != observed:
            raise ValueError("candidate changed visible observation")
        if name == "zero":
            np.testing.assert_array_equal(trace[:, 2:], baseline[:, [1, 2, 3, 8, 9, 10, 11, 12, 13]])
        np.save(folder/(name+".npy"), trace)
        displacement = FRAME.vector_to_task(trace[-1, 2:5] - baseline[-1, 1:4])
        records.append(dict(episode_id=r["episode_id"], group_id=group["group_id"], action=name,
                            modes="|".join(modes), end_modes="|".join(terminal) or "unknown",
                            displacement_m=float(np.linalg.norm(displacement)),
                            depth_change_m=displacement[2],
                            unload=int(preload >= cfg["contact_n"] and wrist @ delta > 0),
                            switches=int(np.count_nonzero(np.diff(trace[:, 1] > 0)))))
    return records


def errors(model, mode, view, delta, target, zero):
    def forecast(d):
        return np.stack([predict(model, mode, t, view, d) for t in TIMES])
    pred = forecast(delta)
    effect = target-zero
    diff = effect-(pred-forecast([0.]*3))
    out = {}
    for block, sl in BLOCKS.items():
        for key, values in (("err", target-pred), ("effect", effect), ("effect_err", diff)):
            out[block+"_"+key] = float(np.sqrt(np.mean(np.sum(values[:, sl]**2, axis=1))))
    return out


def domain_table(scope, source, model, deltas, mapping, records, path):
    variant = model["source"]["variant"]
    fit = list(source.samples(variant, "model_fit"))
    val = list(source.samples(variant, "validation"))
    details, table = [], []
    for record in records:
        folder = path/record["episode_id"]
        view = json.loads((folder/"visible.json").read_bytes())
        name = record["action"]
        def mean(action):
            return windows(np.load(folder/(action+".npy"))[:, -6:], 80, .00025)[1]
        for mode in record["modes"].split("|"):
            metrics = errors(model, mode, view, deltas[name], mean(name), mean("zero"))
            details.append(dict(record, mode=mode, **metrics))
    if details:
        save(path/"validation.csv", details)
    for mode in [scope["negative_control"], *scope["modes"]]:
        for name, d in deltas.items():
            match = support(scope, [mode], d)
            def original(samples):
                return [s for s in samples if mode in s["modes"] and tuple(s["delta"]) == d]
            train = original(fit)
            old = [errors(model, mode, s["view"], d, s["mean"], s["zero_mean"]) for s in original(val)]
            part = [r for r in details if r["mode"] == mode and r["action"] == name]
            row = dict(action_id=name, candidate_id=mapping.get(name, ""), mode=mode,
                       dx_m=d[0], dy_m=d[1], dz_m=d[2], in_domain=match.in_domain,
                       reason=match.reason, support_groups=len(train), old_validation=len(old),
                       new_validation=len(part), unload=sum(r["unload"] for r in part),
                       contact_changed=sum(r["switches"] > 0 for r in part),
                       mode_changed=sum(r["modes"] != r["end_modes"] for r in part),
                       median_displacement_m=np.median([r["displacement_m"] for r in part]) if part else None,
                       median_depth_change_m=np.median([r["depth_change_m"] for r in part]) if part else None,
                       action_release=False)
            if match.in_domain and not (train and old):
                raise ValueError("missing historical support")
            for prefix, samples in (("old", old), ("new", part)):
                for block in BLOCKS:
                    for metric in ("err", "effect", "effect_err"):
                        k = block+"_"+metric
                        row[prefix+"_"+k] = float(np.sqrt(np.mean([s[k]**2 for s in samples]))) if samples else None
            table.append(row)
    return table


def run(plan_only=False):
    with record_run("action_domain", CONFIG) as rec:
        cfg = rec.parameters
        scope, model, source, plan, groups = inputs(cfg)
        deltas, mapping = actions(cfg, scope)
        if model["source"]["variant"] != "base_250" or model["source"]["label"] != "mean":
            raise ValueError("incompatible forecast")
        _write_json(rec.path/"plan.json", plan)
        _write_json(rec.path/"split.json", dict(assignments=groups, actions=deltas, candidates=mapping,
                    plan_sha256=_sha256(rec.path/"plan.json")))
        save(rec.path/"group_report.csv", report(groups))
        rec.event("frozen", _sha256(rec.path/"split.json"))
        records = []
        if not plan_only:
            index = {g["episode_id"]: g for g in groups}
            jobs = [(dict(source.cfg, physics_dt_s=.00025), r, index[r["episode_id"]], deltas, rec.path)
                    for r in plan["episodes"] if r["locked_role"] == "validation"]
            with ProcessPoolExecutor(max_workers=6) as pool:
                for family in pool.map(collect, jobs):
                    records.extend(family)
            expected = {(g["group_id"], a) for g in groups if g["split_role"] == "validation"
                        for a in deltas}
            if len(records) != len(expected) or {(r["group_id"], r["action"]) for r in records} != expected:
                raise ValueError("incomplete paired validation")
            save(rec.path/"branches.csv", records)
        table = domain_table(scope, source, model, deltas, mapping, records, rec.path)
        save(rec.path/"action_domain.csv", table)
        rec.summary.update(plan_only=plan_only, families_reserved=len(groups), actions=len(deltas),
                           candidates=len(mapping), supported=sum(k in scope["actions"] for k in mapping),
                           validation_families=len({r["group_id"] for r in records}),
                           branches=len(records), action_release=False)
    return rec.path


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--plan-only", action="store_true")
    print(run(parser.parse_args().plan_only))
