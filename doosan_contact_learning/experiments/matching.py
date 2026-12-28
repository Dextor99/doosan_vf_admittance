"""T31. Fixed blocks and development-only calipers. No branch or outcome inputs."""
from concurrent.futures import ProcessPoolExecutor
from copy import deepcopy
from collections import Counter
import json

import numpy as np

from contact_sim.sensors import Sensors, CHANNELS
from contact_sim.snapshot import Snapshot
from policy.load_model import classify
from . import action_domain, envelope, peak_data
from .calibration_data import independent
from .decision_data import project
from .identify import checked
from .peg_dual import save
from .peg_pilot import build_run, design
from .records import ROOT, _sha256, _write_json, record_run
from .split import partition, digest, write_rows

CONFIG = ROOT/"configs"/"matching.json"
KINDS = ("wrist", "vision", "history")
FIELDS = ("tip_m", "axis", "force_n", "moment_nm", "feedback_m", "trend_n", "age_s")


def inputs(cfg):
    if (cfg["training"] is not False or cfg["action_release"] is not False
            or cfg["pairs_per_kind"] != 10 or tuple(cfg["kinds"]) != KINDS
            or cfg["decision_step"] != 1200 or cfg["dt_s"] != .00025):
        raise ValueError("unexpected diagnostic protocol")
    protocol = json.loads(checked(peak_data.CONFIG, cfg["peak_sha256"]).read_bytes())
    folder = ROOT/"outputs"/"action_domain"/protocol["domain_run"]
    meta = json.loads(checked(folder/"manifest.json", protocol["domain_manifest_sha256"]).read_bytes())
    original = peak_data.read(folder, meta, "config.json")
    _, _, source, plan, _ = peak_data.archived_domain(folder, meta, original)
    if plan != peak_data.read(folder, meta, "plan.json"):
        raise ValueError("development plan mismatch")
    old = ROOT/"outputs"/"peg_pilot"/source.cfg["previous_run"]
    old_meta = json.loads(checked(old/"manifest.json", source.cfg["previous_manifest_sha256"]).read_bytes())
    _, _, _, _, _, _, read = envelope.frozen_inputs(json.loads(envelope.CONFIG.read_bytes()))
    prior = (peak_data.read(old, old_meta, "plan.json")["episodes"]+source.read("plan.json")["episodes"]
             + read("plan.json")["episodes"]+plan["episodes"])
    dev = [p for p in plan["episodes"] if p["locked_role"] == "validation"]
    if len(dev) != 28:
        raise ValueError("wrong development split")
    return dict(source.cfg, physics_dt_s=cfg["dt_s"]), prior, dev, folder, meta


def register(cfg, settings, prior):
    """Draw two distinct specimens per block. Only the sampler sees their geometry."""
    rng = np.random.default_rng(cfg["seed"])
    seed = cfg["seed"]
    plan = design(dict(settings, seed=seed, split_id=cfg["version"],
                       counts=dict(model_fit=15, residual_cal=0, validation=0)))
    bases = [p for p in plan["episodes"] if p["planned_stage"] != "approach"]
    rows = []
    for k, kind in enumerate(KINDS):
        for i in range(10):
            base = bases[5*k+i//2+15*(i%2)]
            for side in (-1, 1):
                p = deepcopy(base)
                eid = f'{cfg["version"]}_{len(rows):03d}'
                p.update(episode_id=eid, parent_id=eid, source_kind="T31", locked_role="diagnostic",
                         seed=seed+len(rows), block=f"{kind}_{i:02d}", kind=kind, side=side,
                         action="zero", delta=[0.]*3, pulse_n=[0.]*3)
                for field in ("peg_radius_m", "bore_radius_m", "chamfer_m"):
                    p[field] = round(p[field]+rng.uniform(-1, 1)*cfg["geometry_jitter_m"], 10)
                p["part_id"] = f'peg_r{p["peg_radius_m"]:.10f}'
                p["fixture_family"] = f'chamfer_{p["bore_radius_m"]:.10f}_{p["chamfer_m"]:.10f}'
                direction = np.array([np.cos(p["angle_rad"]), np.sin(p["angle_rad"])])
                p["initial"][:2] = (direction*(p["offset_m"]+side*cfg["geometry_jitter_m"])).tolist()
                p["initial_family"] = digest(p["initial"])
                if kind == "wrist":
                    p["overtravel_m"] = settings["overtravel_m"][int(side > 0)]
                    shift = p["overtravel_m"]-base["overtravel_m"]
                    if p["planned_stage"] == "inside":
                        p["target"][:2] = (np.array(p["target"][:2])+direction*shift).tolist()
                    else:
                        p["target"][2] -= shift
                if kind == "history":
                    p["pulse_n"] = [*(side*cfg["history_pulse_n"]*direction), 0.]
                rows.append(p)
    independent(rows, prior)
    plan["episodes"] = rows
    groups, conflicts = partition(plan)
    if conflicts or len({g["group_id"] for g in groups if g["split_role"] == "diagnostic"}) != 60:
        raise ValueError("non-independent parents")
    return plan, {g["episode_id"]: g["group_id"] for g in groups}


def capture(job):
    settings, cfg, parent, path, development = job
    directory = path/parent["episode_id"]
    directory.mkdir()
    run, start, _ = build_run(settings, parent, directory)
    sensors_cfg = deepcopy(settings["sensors"])
    if development:
        run.cfg["seed"] += 100000
    elif parent["kind"] == "vision":
        sensors_cfg["vision"]["registration_m"][0] = parent["side"]*cfg["registration_x_m"]
    if not development and parent["kind"] == "history":
        run.forces_n = np.zeros((start, 3))
        lo, hi = cfg["pulse_steps"]
        if not 0 <= lo < hi < start:
            raise ValueError("pulse crosses decision")
        run.forces_n[lo:hi] = parent["pulse_n"]
    sensors = Sensors(run, sensors_cfg)
    earlier = None
    for row in run.samples(observe_solve=sensors):
        if row["step"] == start-sensors.period["pose"]:
            earlier = sensors.observation()["pose"]["frames"][-1]["value"]
        if row["step"] == start-1 and not development:
            Snapshot.capture(run, parent["episode_id"]).save(directory/"initial.npz")
        if row["step"] == start:
            break
    log = sensors.observation()
    frames = {k: log[k]["frames"] for k in CHANNELS}
    _write_json(directory/"frames.json", frames)
    view = project(frames, start, cfg["dt_s"], sensors_cfg)
    _write_json(directory/"visible.json", view)
    return view, earlier


def verify_snapshot(directory, cfg):
    """Reproduce the decision from the pre-step checkpoint under a changed command."""
    run = Snapshot.load(directory/"initial.npz").restore()
    if run.step != cfg["decision_step"] or run.records["sensors"]["next_step"] != run.step:
        raise ValueError("wrong decision boundary")
    sensors = Sensors(run)
    next(run.samples(observe_solve=sensors, command_offset=lambda i: np.array([0., 0., .00002])))
    log = sensors.observation()
    frames = {k: log[k]["frames"] for k in CHANNELS}
    if frames != json.loads((directory/"frames.json").read_bytes()):
        raise ValueError("decision frames changed")
    return project(frames, run.step-1, cfg["dt_s"], sensors.cfg)


def features(view, settings):
    if view is None:
        return None
    vision = view["vision"]["values"][-1]
    pose = view["pose"]["values"][-1]
    wrench = np.array([w["wrench"] for w in view["wrist"]["values"]])
    if wrench.shape != (8, 6):
        return None
    magnitude = np.linalg.norm(wrench[:, :3], axis=1)
    return dict(modes=tuple(classify(view, settings)[0]), tip_m=vision["tip_m"], axis=vision["axis"],
                force_n=wrench[-1, :3], moment_nm=wrench[-1, 3:],
                feedback_m=pose["reference_m"]+pose["error_m"],
                trend_n=float(magnitude[4:].mean()-magnitude[:4].mean()),
                age_s=[view[k]["age_s"] for k in CHANNELS]+[view["skew_s"]])


def distances(a, b):
    return {k: float(np.max(np.abs(np.asarray(a[k])-b[k]))) for k in FIELDS}


def calibrate(cfg, settings, measures):
    limits = {k: float(np.quantile([r[k] for r in measures], cfg["quantile"], method="higher"))
              for k in FIELDS}
    limits["age_s"] = max(limits["age_s"], cfg["dt_s"])
    limits["feedback_m"] = max(limits["feedback_m"], settings["step_m"]/5)
    if any(not np.isfinite(v) or v <= 0 for v in limits.values()):
        raise ValueError("invalid development calipers")
    return limits


def assess(kind, a, b, limits):
    if kind not in KINDS:
        raise ValueError("unknown contrast")
    if a is None or b is None:
        return dict(reason="invalid_observation")
    diff = distances(a, b)
    norm = {k: diff[k]/limits[k] for k in FIELDS}
    fixed = dict(wrist=("tip_m", "axis"), vision=("force_n", "moment_nm"),
                 history=("tip_m", "axis", "force_n", "moment_nm", "feedback_m"))[kind]+("age_s",)
    reasons = []
    if len(a["modes"]) != 1 or a["modes"] != b["modes"] or a["modes"][0] not in ("mouth", "inside"):
        reasons.append("stage")
    reasons.extend(k for k in fixed if norm[k] > 1)
    contrast = norm[dict(wrist="force_n", vision="tip_m", history="trend_n")[kind]]
    if contrast <= 1:
        reasons.append("weak_contrast")
    if kind == "history" and a["trend_n"]*b["trend_n"] >= 0:
        reasons.append("same_trend")
    return dict(reason="|".join(reasons), distance=max(norm[k] for k in fixed), contrast=contrast,
                modes_a="|".join(a["modes"]), modes_b="|".join(b["modes"]),
                trend_a_n=a["trend_n"], trend_b_n=b["trend_n"], **diff)


def run():
    with record_run("matching", CONFIG) as rec:
        cfg, path = rec.parameters, rec.path
        settings, prior, dev, folder, meta = inputs(cfg)
        plan, groups = register(cfg, settings, prior)
        _write_json(path/"plan.json", plan)
        _write_json(path/"groups.json", groups)
        rec.event("design_frozen", _sha256(path/"plan.json"))
        with ProcessPoolExecutor(max_workers=6) as pool:
            measures = []
            jobs = [(settings, cfg, p, path, True) for p in dev]
            for p, (repeat, earlier) in zip(dev, pool.map(capture, jobs)):
                eid = p["episode_id"]
                original = peak_data.read(folder, meta, eid+"/visible.json")
                a, b = features(original, settings), features(repeat, settings)
                b["feedback_m"] = earlier["reference_m"]+earlier["error_m"]
                measures.append(dict(episode_id=eid, **distances(a, b)))
            save(path/"development.csv", measures)
            limits = calibrate(cfg, settings, measures)
            _write_json(path/"calipers.json", limits)
            rec.event("calipers_frozen", _sha256(path/"calipers.json"))
            parents = plan["episodes"]
            jobs = [(settings, cfg, p, path, False) for p in parents]
            views = [features(v, settings) for v, _ in pool.map(capture, jobs)]
        for parent in parents:
            directory = path/parent["episode_id"]
            if verify_snapshot(directory, cfg) != json.loads((directory/"visible.json").read_bytes()):
                raise ValueError("decision replay mismatch")
        rec.event("verified_snapshots", str(len(parents)))
        rows = []
        for i in range(0, len(parents), 2):
            left, right = parents[i:i+2]
            a, b = left["episode_id"], right["episode_id"]
            if left["block"] != right["block"] or (left["side"], right["side"]) != (-1, 1):
                raise ValueError("unexpected block order")
            metrics = assess(left["kind"], views[i], views[i+1], limits)
            rows.append(dict(schema_version=1, run_id=path.name, task_id="peg", split_role="diagnostic",
                             kind=left["kind"], block=left["block"], episode_a=a, episode_b=b,
                             group_a=groups[a], group_b=groups[b], **metrics))
        save(path/"distances.csv", rows)
        for filename, match in (("matched_pairs.csv", True), ("unmatched.csv", False)):
            write_rows(path/filename, list(dict.fromkeys(k for r in rows for k in r)),
                       [r for r in rows if (not r["reason"]) == match])
        rec.summary.update(parents=len(groups), development=len(dev), blocks=len(rows),
                           matched=sum(not r["reason"] for r in rows), match_rate=sum(not r["reason"] for r in rows)/len(rows), training=False, action_release=False)
        for kind in KINDS:
            part = [r for r in rows if r["kind"] == kind]
            hits = sum(not r["reason"] for r in part)
            rec.summary[kind] = dict(attempted=len(part), matched=hits, match_rate=hits/len(part),
                                     reasons=dict(Counter(k for r in part for k in r["reason"].split("|") if k)))
    return path


if __name__ == "__main__":
    print(run())
