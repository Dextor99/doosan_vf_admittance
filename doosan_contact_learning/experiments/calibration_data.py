"""T24 frozen model inputs and independent offline diagnostics."""
from concurrent.futures import ProcessPoolExecutor
from datetime import datetime, timezone
import json

from .identify import checked
from .identify_dual import Archive
from .peg_dual import ACTIONS, SCOPE, STAGES, collect_one, design, save
from .records import ROOT, _sha256, _write_json, record_run
from .split import partition, report

CONFIG = ROOT/"configs"/"calibration_v1.json"


def inputs(cfg):
    scope = json.loads(checked(ROOT/"configs"/"t24_scope.json",cfg["scope_sha256"]).read_bytes())
    folder = ROOT/"outputs"/"identify_dual"/scope["identification_run"]
    frozen = json.loads(checked(folder/"frozen.json",scope["frozen_sha256"]).read_bytes())
    models = {}
    for name in [scope["primary"],*scope["controls"]]:
        model = json.loads(checked(folder/"models"/name,frozen[name]).read_bytes())
        src = model["source"]
        if name != f"{src['variant']}_{src['label']}.json" or model["calibrated"]:
            raise ValueError("wrong model")
        models[name] = model
    source = Archive(models[scope["primary"]]["source"])
    fit = {g["group_id"] for g in source.groups if g["split_role"]=="model_fit"}
    for model in models.values():
        if (set(model["fit_groups"])!=fit or model["source"]["source_run"]!=source.base.name
                or model["source"]["source_manifest_sha256"]!=_sha256(source.base/"manifest.json")):
            raise ValueError("model training provenance mismatch")
    return scope, models, source


def diagnostic_plan(cfg, source):
    count = cfg["diagnostic_per_action"]*len(ACTIONS)
    # Generate one balanced block per stage, then lock every row to diagnostic.
    plan = design(dict(source.cfg, seed=cfg["diagnostic_seed"], split_id=cfg["split_id"],
                       counts=dict(model_fit=count,residual_cal=0,validation=0)))
    for r in plan["episodes"]:
        r["locked_role"] = "diagnostic"
    prior = ROOT/"outputs"/"peg_pilot"/source.cfg["previous_run"]
    manifest = json.loads(checked(prior/"manifest.json",source.cfg["previous_manifest_sha256"]).read_bytes())
    v1 = json.loads(checked(prior/"plan.json",manifest["artifact_sha256"]["plan.json"]).read_bytes())
    previous = v1["episodes"] + source.read("plan.json")["episodes"]
    independent(plan["episodes"],previous)
    assignments, conflicts = partition(plan)
    if (conflicts or len(assignments)!=3*count or any(g["split_role"]!="diagnostic" for g in assignments)
            or len({g["group_id"] for g in assignments})!=3*count):
        raise ValueError("invalid diagnostic split")
    return plan, assignments


def independent(rows, previous):
    for k in (*SCOPE,"seed"):
        values = {r[k] for r in rows}
        if not rows or len(values)!=len(rows) or values.intersection(r[k] for r in previous):
            raise ValueError(f"diagnostic overlap: {k}")


def run():
    with record_run("calibration_data",CONFIG) as rec:
        scope, models, source = inputs(rec.parameters)
        plan, assignments = diagnostic_plan(rec.parameters, source)
        groups = {g["episode_id"]:g for g in assignments}
        _write_json(rec.path/"plan.json",plan)
        _write_json(rec.path/"split.json",dict(assignments=assignments,
            frozen_utc=datetime.now(timezone.utc).isoformat(),plan_sha256=_sha256(rec.path/"plan.json")))
        save(rec.path/"group_report.csv",report(assignments))
        rec.event("frozen",_sha256(rec.path/"split.json"))
        jobs = [(source.cfg,r,groups[r["episode_id"]],"base",dt,rec.path,False)
                for r in plan["episodes"] for dt in source.cfg["time_steps_s"]]
        rows = []
        with ProcessPoolExecutor(max_workers=6) as pool:
            for row,_ in pool.map(collect_one,jobs):
                rec.event(row["status"],row["episode_id"]+"/"+row["variant"])
                rows.append(row)
        save(rec.path/"trajectory_manifest.csv", rows)
        if any(row["status"]!="ok" for row in rows):
            raise ValueError("incomplete diagnostics")
        rec.summary.update(source=source.base.name,groups=len(groups),trajectories=len(rows),
                           shared_entities=0,role="diagnostic")
    return rec.path


if __name__=="__main__":
    print(run())
