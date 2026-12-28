"""T24a. Paired R2 branches for one frozen split role at a time."""
from concurrent.futures import ProcessPoolExecutor
import json

from . import action_domain as domain
from . import envelope
from .calibrate import archive_groups
from .identify import checked
from .peg_dual import save
from .records import ROOT, _sha256, _write_json, record_run

CONFIG = ROOT/"configs"/"peak_v1.json"


def read(folder, meta, name):
    return json.loads(checked(folder/name, meta["artifact_sha256"][name]).read_bytes())


def archived_domain(folder, meta, original):
    # Both callers verify the manifest against the frozen domain protocol first.
    scope, model, source, plan, groups = domain.inputs(original)
    saved = read(folder, meta, "plan.json")
    if saved != plan:
        if meta["artifact_sha256"]["plan.json"] != "0d606a3c50b2a5b5018cee0d43f1d92f38ec5b562731dc6d7c7fcb032d3a17f8":
            raise ValueError("unrecognized R2 plan")
        groups = archive_groups(plan, saved)
    return scope, model, source, plan, groups


def inputs(cfg):
    folder = ROOT/"outputs"/"action_domain"/cfg["domain_run"]
    meta = json.loads(checked(folder/"manifest.json", cfg["domain_manifest_sha256"]).read_bytes())
    original = read(folder, meta, "config.json")
    if cfg != json.loads(CONFIG.read_bytes()):
        raise ValueError("unexpected protocol")
    if (meta["status"] != "completed" or meta["stage"] != "action_domain"
            or cfg["action_release"] is not False or cfg["target"] != .9):
        raise ValueError("invalid R2 configuration")
    scope, model, source, plan, groups = archived_domain(folder, meta, original)
    deltas, mapping = domain.actions(original, scope)
    split = read(folder, meta, "split.json")
    if (plan != read(folder, meta, "plan.json") or split["assignments"] != groups
            or split["actions"] != {k: list(v) for k, v in deltas.items()}
            or split["candidates"] != mapping or original["seed"] != 52062):
        raise ValueError("R2 plan changed")
    base = json.loads(envelope.CONFIG.read_bytes())
    radii = envelope.frozen_inputs(base)[3]
    return plan, split, dict(source.cfg, physics_dt_s=.00025), model, radii, base


def jobs(plan, split, settings, path, role):
    if role not in ("residual_cal", "diagnostic"):
        raise ValueError("forbidden R2 role")
    index = {g["episode_id"]: g for g in split["assignments"]}
    selected = []
    for r in plan["episodes"]:
        g = index[r["episode_id"]]
        if g["split_role"] != r["locked_role"]:
            raise ValueError("role mismatch")
        if g["split_role"] == role:
            selected.append((settings, r, g, split["actions"], path))
    if len(selected) != 42 or len({job[2]["group_id"] for job in selected}) != 42:
        raise ValueError("incomplete or overlapping R2 groups")
    return selected


def collect(rec, role, plan, split, settings):
    selected = jobs(plan, split, settings, rec.path, role)
    _write_json(rec.path/"split.json", split)
    rec.event("frozen", _sha256(rec.path/"split.json"))
    records = []
    with ProcessPoolExecutor(max_workers=6) as pool:
        for family in pool.map(domain.collect_family, *zip(*selected)):
            records.extend(family)
    expected = {(job[2]["group_id"], a) for job in selected for a in split["actions"]}
    if len(records) != 672 or {(r["group_id"], r["action"]) for r in records} != expected:
        raise ValueError("incomplete R2 branches")
    save(rec.path/"branches.csv", records)
    rec.summary.update(role=role, families=len(selected), branches=len(records), action_release=False)
    return selected


def calibration_data():
    with record_run("peak_data", CONFIG) as rec:
        plan, split, settings, *_ = inputs(rec.parameters)
        collect(rec, "residual_cal", plan, split, settings)
    return rec.path


if __name__ == "__main__":
    print(calibration_data())
