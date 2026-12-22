"""T22 independent three-slide MuJoCo trajectories. No fitting or final test access."""
import argparse
from datetime import datetime, timezone
import json
from math import pi
from xml.etree import ElementTree as ET

import mujoco as mj
import numpy as np

from contact_sim.fixture import ChamferBore, PEG_HALF_LENGTH_M, PLATE_HALF_THICKNESS_M
from contact_sim.frames import insertion_frame, validate_units
from contact_sim.plant import bore_model_xml
from contact_sim.sensors import Sensors, CHANNELS, ticks
from contact_sim.snapshot import TrackingRun
from contact_sim.wrench import peg_loads
from .decision_data import project
from .records import ROOT, record_run, _write_json, _sha256
from .split import SCOPE, partition, report, write_rows, digest

CONFIG = ROOT/"configs"/"peg_pilot.json"
STAGES = ("approach", "mouth", "inside")
ROLES = ("model_fit", "residual_cal", "validation")
ACTIONS = ("zero", "+x", "-x", "+y", "-y", "+z", "-z")
W = ("fx_n", "fy_n", "fz_n", "mx_nm", "my_nm", "mz_nm")
FRAME = insertion_frame()


def design(cfg):
    """Draw physical specimens before collection. Repeated dimensions share an entity."""
    rng = np.random.default_rng(cfg["seed"])
    rows = []
    for stage in STAGES:
        for role in ROLES:
            n = cfg["counts"][role]
            def levels(options):
                return rng.permutation(np.resize(options, n))
            actions = levels(ACTIONS)
            sectors = levels(range(4))
            loads = levels(cfg["overtravel_m"])
            friction = levels(cfg["friction"])
            for i in range(n):
                angle = sectors[i]*pi/2 + rng.uniform(-.55, .55)
                peg, bore, chamfer = [round(rng.uniform(*cfg[k]), 10) for k in
                    ("peg_radius_range_m", "bore_radius_range_m", "chamfer_range_m")]
                offset = rng.uniform(.0001, .0009) if stage == "approach" else (
                    rng.uniform(.00105, .00132) if stage == "mouth" else rng.uniform(.00006, .00025))
                over = 0. if stage == "approach" else float(loads[i])
                depth = dict(approach=-.0014, mouth=-.00045, inside=.00165)[stage]
                target_depth = dict(approach=-.00065,
                    mouth=bore-peg+chamfer-offset+over, inside=.0021)[stage]
                target_offset = bore-peg+over if stage == "inside" else offset
                direction = np.array([np.cos(angle), np.sin(angle)])
                def center(r, d):
                    return [*(r*direction), PLATE_HALF_THICKNESS_M+PEG_HALF_LENGTH_M-d]
                initial = center(offset, depth)
                action = str(actions[i])
                u = np.zeros(3)
                if action != "zero":
                    u["xyz".index(action[1])] = cfg["step_m"]*(1 if action[0]=="+" else -1)
                eid = f"{cfg['split_id']}_{len(rows):03d}"
                rows.append(dict(episode_id=eid, task_id="peg", source_kind="simulation",
                    parent_id=eid, locked_role=role, part_id=f"peg_r{peg:.10f}",
                    fixture_family=f"chamfer_{bore:.10f}_{chamfer:.10f}",
                    initial_family=digest(initial), seed=cfg["seed"]+len(rows),
                    planned_stage=stage, sector=int(sectors[i]), angle_rad=float(angle),
                    peg_radius_m=peg, bore_radius_m=bore, chamfer_m=chamfer,
                    offset_m=offset, friction=float(friction[i]), overtravel_m=over,
                    clamp_rad=float(rng.uniform(0, 2*pi/32)),
                    initial=initial, target=center(target_offset, target_depth),
                    action=action, delta=u.tolist()))
    return dict(schema_version=1, split_id=cfg["split_id"], seed=cfg["seed"],
                isolation=SCOPE, roles=list(ROLES), leave_task_out=None, previous_run=None,
                test_id=[], test_ood=[], episodes=rows)


def freeze(rec, plan):
    path = rec.path
    _write_json(path/"plan.json", plan)
    assignments, conflicts = partition(plan)
    write_rows(path/"conflicts.csv", ["left", "right", "chain"], conflicts)
    stats = report(assignments)
    write_rows(path/"group_report.csv", list(stats[0]), stats)
    rows = plan["episodes"]
    groups = {a["episode_id"]: a for a in assignments}
    ok = (not conflicts and len(set(a["group_id"] for a in assignments)) == len(rows)
          and set(a["split_role"] for a in assignments) == set(ROLES)
          and all(groups[r["episode_id"]]["split_role"] == r["locked_role"] for r in rows)
          and len({r["seed"] for r in rows}) == len(rows)
          and all(sum(r["planned_stage"] == s and r["locked_role"] == role for r in rows)
                  == rec.parameters["counts"][role] > 0 for s in STAGES for role in ROLES))
    _write_json(path/"validation.json", dict(valid=ok, conflicts=conflicts,
                groups=len(assignments), peg_fit_cal_available=ok))
    if not ok:
        raise ValueError("independent sources required before simulation")
    _write_json(path/"split.json", dict(schema_version=1, split_id=plan["split_id"],
        frozen_utc=datetime.now(timezone.utc).isoformat(), seed=plan["seed"], isolation=SCOPE,
        input_sha256=_sha256(path/"plan.json"), assignments=assignments, leave_task_out=None))
    rec.event("frozen", _sha256(path/"split.json"))
    return groups


def classify(view, cfg):
    """Use only the delayed vision and filtered wrist values, never scheduled stage."""
    z = view["vision"]["values"][-1]["tip_m"][2]
    force = np.linalg.norm(np.mean([v["wrench"][:3] for v in view["wrist"]["values"]], axis=0))
    band = cfg["depth_band_m"]
    modes = []
    if z <= band:
        modes.append("approach")
    if z >= -band and z <= .001+band and force >= cfg["contact_n"]:
        modes.append("mouth")
    if z >= .001-band:
        modes.append("inside")
    return modes, float(force)


def build_run(cfg, r, folder):
    fixture = ChamferBore(peg_radius_m=r["peg_radius_m"], bore_radius_m=r["bore_radius_m"],
                          rotation_rad=r["clamp_rad"], axial_m=r["chamfer_m"], radial_m=r["chamfer_m"])
    motion = dict(cfg["motion"], initial_center_world_m=r["initial"],
                  target_center_world_m=r["target"], seed=r["seed"])
    for key in ("physics_dt_s", "control_dt_s", "move_duration_s", "hold_duration_s"):
        motion[key] = cfg[key]
    validate_units(motion["units"])
    dt = motion["physics_dt_s"]
    start, stride = ticks(cfg["decision_s"], dt), ticks(.02, dt)
    if (motion["control_dt_s"] != .02 or start % stride or
            ticks(motion["move_duration_s"]+motion["hold_duration_s"], dt) != start+5*stride):
        raise ValueError("invalid action clock")
    root = ET.fromstring(bore_model_xml(motion, fixture))
    root.find("option").set("ccd_tolerance", "1e-12")
    root.find(".//geom[@name='peg']").set("size", f"{r['peg_radius_m']} {PEG_HALF_LENGTH_M}")
    for geom in root.iter("geom"):
        geom.set("friction", f"{r['friction']} 0.005 0.0001")
    xml = ET.tostring(root, encoding="unicode")
    (folder/"model.xml").write_text(xml)
    model = mj.MjModel.from_xml_string(xml)
    run = TrackingRun(model, motion)
    return run, start, stride


def simulate(cfg, r, folder, *, audit=None):
    run, start, stride = build_run(cfg, r, folder)
    model, dt = run.model, run.model.opt.timestep
    mj.mj_forward(model, run.data)
    penetration = max([0.] + [-c.dist for c in run.data.contact])
    if penetration > 0:
        return dict(status="initial_penetration", initial_penetration_m=penetration)
    raw, arrivals = [], []
    sensors = Sensors(run, cfg["sensors"],
        on_raw_wrist=lambda seq, v: raw.append(dict(seq=seq, sampled=seq*sensors.period["wrist"], value=v)),
        on_receive=lambda step, msg, reason: arrivals.append(dict(message=msg, reason=reason)))
    trace, decision = [], {}
    def collect(model, data, row):
        sensors(model, data, row)
        if audit is not None:
            audit(run, row, start)
        load = peg_loads(model, data)[3].task(FRAME)
        trace.append([row["step"], *[row[a+"_m"] for a in "xyz"],
                      *[row["cmd_"+a+"_m"] for a in "xyz"], row["penetration_m"],
                      *load.force, *load.moment])
        if row["step"] == start:
            decision.update(sensors.observation())
    shift = FRAME.vector_to_world(r["delta"])
    def command(i):
        return shift*min(5, max(0, 1+(i-start)//stride))/5
    for _ in run.samples(contact_details=True, command_offset=command, observe_solve=collect):
        pass
    trace = np.array(trace)
    np.save(folder/"trace.npy", trace)
    _write_json(folder/"sensors.json", dict(dt_s=dt, clock="simulation", raw_wrist=raw,
        arrivals=arrivals, pending=sensors.state["pending"], decision=decision))
    result = dict(initial_penetration_m=penetration, decision_step=start)
    if any(decision[k]["status"] != "ok" for k in CHANNELS):
        return dict(result, status="invalid_observation")
    messages = {k: decision[k]["frames"] for k in CHANNELS}
    view = project(messages, start, dt, cfg["sensors"], selected=True)
    _write_json(folder/"visible.json", view)
    modes, preload = classify(view, cfg)
    tip = FRAME.point_to_task(trace[start, 1:4]) + [0, 0, PEG_HALF_LENGTH_M]
    error = tip - view["vision"]["values"][-1]["tip_m"]
    result.update(status="ok" if modes else "unknown_mode", modes="|".join(modes),
                  preload_n=preload, **dict(zip(("ex_m","ey_m","ez_m"), error)))
    return result


def labels(folder, step, stride):
    trace = np.load(folder/"trace.npy")
    w = trace[step:, -6:]
    if (len(w) != 5*stride+1 or not np.isfinite(trace).all() or
            not np.array_equal(trace[:, 0], np.arange(len(trace)))):
        raise ValueError("incomplete physical trace")
    targets = []
    for k in range(1, 6):
        targets.append(dict(ms=k*20, **dict(zip(W, w[k*stride]))))
    peaks = {}
    for name, v in zip((*W, "force_n", "moment_nm"),
                       (*w.T, np.linalg.norm(w[:, :3], axis=1), np.linalg.norm(w[:, 3:], axis=1))):
        idx = int(np.argmax(abs(v)))
        peaks[name] = v[idx]
        peaks[name+"_step"] = step+idx
    return targets, peaks


def coverage(rows, cfg):
    table = []
    for stage in STAGES:
        for role in ROLES:
            good = [r for r in rows if r["status"] == "ok" and r["split_role"] == role
                    and stage in r["modes"].split("|")]
            def add(factor, level, subset):
                table.append(dict(stage=stage, role=role, factor=factor, level=level,
                                  families=len({r["group_id"] for r in subset}),
                                  status="covered" if subset else "missing"))
            add("all", "any", good)
            for factor, levels in [("action", ACTIONS), ("sector", range(4)),
                                   ("friction", cfg["friction"]), ("overtravel_m", (0., *cfg["overtravel_m"]))]:
                for level in levels:
                    add(factor, level, [r for r in good if r[factor] == level])
            for key, edges in [("preload_n", (.008, .03, .06)), ("clamp_rad", (.1,)),
                               ("offset_m", (.0003, .001, .0012)),
                               ("ex_m", (-.00012, 0, .00012)), ("ey_m", (-.00012, 0, .00012)),
                               ("ez_m", (-.0001, 0, .0001))]:
                for low, high in zip((-np.inf, *edges), (*edges, np.inf)):
                    add(key, f"[{low},{high})", [r for r in good if low <= r[key] < high])
            add("unload", "opposes_preload", [r for r in good if r["unload"]])
            add("unload", "force_decreased", [r for r in good if r["unload"] and r["drop_n"] > 0])
            for action in ACTIONS:
                for mu in cfg["friction"]:
                    add("action_friction", f"{action}/{mu}",
                        [r for r in good if r["action"] == action and r["friction"] == mu])
    return table


def collect(rec, plan, groups):
    cfg = rec.parameters
    rows, targets, peaks = [], [], []
    stride = ticks(.02, cfg["physics_dt_s"])
    for r in plan["episodes"]:
        eid = r["episode_id"]
        folder = rec.path/eid
        folder.mkdir()
        assignment = groups[eid]
        row = {k: v for k, v in r.items() if k not in ("initial", "target", "locked_role", "delta")}
        row.update(split_role=assignment["split_role"], group_id=assignment["group_id"],
                   **dict(zip(("dx_m","dy_m","dz_m"), r["delta"])))
        try:
            row.update(simulate(cfg, r, folder))
        except RuntimeError as exc:
            row.update(status="solver_failure", error=str(exc))
        if row["status"] == "ok":
            t, p = labels(folder, row["decision_step"], stride)
            targets.extend(dict(episode_id=eid, **x) for x in t)
            peaks.append(dict(episode_id=eid, **p))
            view = json.loads((folder/"visible.json").read_bytes())
            force = np.mean([v["wrench"][:3] for v in view["wrist"]["values"]], axis=0)
            force_trace = np.load(folder/"trace.npy")[row["decision_step"]:, -6:-3]
            row["drop_n"] = float(np.linalg.norm(force_trace[0])-np.linalg.norm(force_trace[-1]))
            row["unload"] = int(row["preload_n"] >= cfg["contact_n"] and force @ r["delta"] > 0)
        _write_json(folder/"status.json", row)
        rec.event(row["status"], eid)
        rows.append(row)
    table = coverage(rows, cfg)
    for name, items in [("trajectory_manifest", rows), ("coverage", table),
                        ("horizons", targets), ("peaks", peaks)]:
        write_rows(rec.path/(name+".csv"), list(dict.fromkeys(k for x in items for k in x)), items)
    rec.summary.update(trajectories=len(rows), valid=len(peaks), horizon_rows=len(targets),
                       groups=len(groups), missing_bins=sum(x["status"]=="missing" for x in table),
                       ambiguous=sum("|" in r.get("modes","") for r in rows),
                       observed_counts={f"{x['stage']}/{x['role']}":x["families"]
                                        for x in table if x["factor"] == "all"},
                       unloads=sum(r.get("unload",0) for r in rows),
                       decreased=sum(1 for r in rows if r.get("unload") and r["drop_n"] > 0))


def run(plan_only=False):
    with record_run("peg_pilot", CONFIG) as rec:
        plan = design(rec.parameters)
        groups = freeze(rec, plan)
        rec.summary.update(plan_only=plan_only, plan_digest=digest(plan))
        if not plan_only:
            collect(rec, plan, groups)
    return rec.path


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--plan-only", action="store_true")
    print(run(parser.parse_args().plan_only))
