"""T20. Independent continuous references, both replay orders and matched physics checks."""
import argparse
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
import json
import math
from pathlib import Path

import mujoco as mj
import numpy as np

from contact_sim.admittance import AdmittanceConfig, LateralAdmittance
from contact_sim.fixture import ChamferBore
from contact_sim.sensors import CHANNELS, Sensors, ticks
from contact_sim.snapshot import Snapshot, TrackingRun
from .closed_loop import grid_for
from .records import ROOT, record_run
from .replay import compare, correction, outcomes, trace
from .sensitivity import FACTORS, approach_setup, save

CONFIG = ROOT / "configs" / "replay_suite.json"
MEASURES = ("peak_n", "lateral_impulse_mns", "final_depth_mm", "max_fitted_depth_mm")


def variants(plant):
    grid = grid_for(plant)
    dt, n, phase, tol = grid[0]
    settings = {"base": grid[0], "fine": (dt, 2*n, phase, tol),
                "seam": (dt, n, "seam", tol), "half_dt": (dt/2, n, phase, tol)}
    if not all(f in grid for f in settings.values()):
        raise ValueError("Need double the segments and half the timestep")
    return settings


def forcing(cfg, case, dt, seed):
    """Hold the same seeded load per control interval on both integration grids."""
    motion = cfg["plant"]["motion"]
    stride = ticks(motion["control_dt_s"], dt)
    steps = ticks(motion["move_duration_s"] + motion["hold_duration_s"], dt)
    rng = np.random.default_rng(seed)
    forces = np.zeros((steps, 3))
    noise = rng.uniform(-1., 1., math.ceil(steps/stride))
    forces[:, 2] = np.repeat(noise, stride)[:steps] * cfg["axial_disturbance_n"]
    if "pulse_s" in case:
        start, stop = (ticks(t, dt) for t in case["pulse_s"])
        forces[start:stop] += case["force_world_n"]
    return forces


def annotated(run, rows, sensors):
    """Freeze queue membership at each tick. Generated packets are never edited."""
    state = sensors.state
    for row in rows:
        yield dict(row, controller=run.admittance.state, force_sum=tuple(run.force_sum),
                   mean_task=tuple(run.mean_task), external=tuple(run.data.qfrc_applied),
                   sensor_tick=state["next_step"], filtered=state["filtered"],
                   previous_cmd=state["previous_cmd"], pending=tuple(state["pending"]),
                   delivered=tuple(tuple(state["delivered"][n]) for n in CHANNELS),
                   invalid=state["invalid"].copy(),
                   observation=sensors.observation() if row["command_update"] else None)


def fitted_depth(row, bore):
    """Conservative diagnostic: entire tip inside the nominal circular profile."""
    depth = row["depth_m"]
    if not 0 < depth <= bore.plate_thickness_m:
        return 0.
    clearance = bore.clearance_m + bore.radial_m * max(0., 1-depth/bore.axial_m)
    return depth if math.hypot(row["x_m"], row["y_m"]) <= clearance else 0.


def check_stage(case, previous, lateral_force, loaded_contacts, axial_m):
    stage = case["stage"]
    if stage == "unload":
        # Losing wall contact after releasing a preload is a legitimate response.
        ok = loaded_contacts > 0 and not any(lateral_force) and case["cut_s"] >= case["pulse_s"][1]
    elif stage == "load":
        ok = loaded_contacts > 0 and any(lateral_force) and previous["contacts"] > 0
    elif stage == "free":
        ok = previous["contacts"] == 0
    else:
        ok = previous["contacts"] > 0 and 0 < previous["depth_m"] < axial_m
    if not ok:
        raise RuntimeError(f"Unexpected stage at {case['name']}")


def summarize_pair(refs, first, factors, bore):
    dt = factors[0]
    a, b = (refs[k][0] for k in "AB")
    if any(x["cmd_z_m"] != y["cmd_z_m"] or x["external"] != y["external"]
           for x, y in zip(a, b, strict=True)):
        raise RuntimeError("Unequal axial command or disturbance")
    result = dict(zip(FACTORS, factors))
    for field in ("cmd", "position"):
        prefix = "cmd_" if field == "cmd" else ""
        result["first_"+field] = next((x["step"] for x, y in zip(a, b)
            if any(x[prefix+k+"_m"] != y[prefix+k+"_m"] for k in "xy")), None)
    if result["first_cmd"] != first or result["first_position"] != first + 1:
        raise RuntimeError("Missing or mistimed action response")
    i = first-a[0]["step"]
    if a[i]["observation"] != b[i]["observation"] or a[i]["observation"] is None:
        raise RuntimeError("Inputs differed at the first differing command")
    for action, rows in (("A", a[i:]), ("B", b[i:])):
        metrics = outcomes(rows, dt)
        metrics["max_fitted_depth_mm"] = 1000*max(fitted_depth(r, bore) for r in rows)
        result.update({action+"_"+k: v for k, v in metrics.items()})
    for key in MEASURES:
        result["delta_"+key] = result["B_"+key] - result["A_"+key]
    return result


def run_case(job):
    cfg, index, case, folder, parent_id, variant, factors = job
    plant = cfg["plant"]
    dt, segments, phase, _ = factors
    name = case["name"]
    xy = case["xy_m"]
    radius = math.hypot(*xy)
    direction = tuple(-v/radius for v in xy) if radius else (-1., 0.)
    motion, xml = approach_setup(plant, factors, xy)
    motion["seed"] += index
    stride = ticks(motion["control_dt_s"], dt)
    cut = ticks(case["cut_s"], dt)
    first = ((cut+stride-1)//stride)*stride
    forces = forcing(cfg, case, dt, motion["seed"])
    bore = ChamferBore(segments=segments, rotation_rad=math.pi/segments if phase=="seam" else 0.,
                       radial_m=plant["radial_m"], axial_m=plant["axial_m"])

    def drive(run, action):
        sensors = Sensors(run, cfg["sensors"])
        offset = correction(action, first, stride, cfg["correction_m"], direction)
        rows = run.samples(contact_details=True, observe_solve=sensors, command_offset=offset)
        return rows, sensors

    # Both references start from reset. No restore, forward solve or extra queue read.
    refs, diffs, info = {}, [], {}
    path = folder / (name+".npz")
    for action in "AB":
        control = LateralAdmittance(AdmittanceConfig(**plant["controller"]))
        run = TrackingRun(mj.MjModel.from_xml_string(xml), motion, control, forces_n=forces)
        rows, sensors = drive(run, action)
        loaded_contacts = 0
        for step in range(cut):
            previous = next(rows)
            if previous["contacts"] and any(forces[step, :2]):
                loaded_contacts += 1
        if variant == "base":
            snap = Snapshot.capture(run, parent_id)
            if action == "A":
                snap.save(path)
                info = dict(snapshot=name, parent=parent_id, stage=case["stage"],
                    file=path.relative_to(folder.parent).as_posix(), loaded_contact_steps=loaded_contacts,
                    step=cut, time_s=case["cut_s"], cycle_steps=cut % stride,
                    first_command_step=first, seed=motion["seed"], x_m=run.data.qpos[0],
                    y_m=run.data.qpos[1], previous_depth_m=previous["depth_m"],
                    contacts_previous=previous["contacts"], pending=len(sensors.state["pending"]),
                    force_x_n=forces[cut, 0], force_y_n=forces[cut, 1],
                    B_dx_m=direction[0]*cfg["correction_m"], B_dy_m=direction[1]*cfg["correction_m"])
                check_stage(case, previous, forces[cut, :2], loaded_contacts, bore.axial_m)
            elif snap != Snapshot.load(path):
                raise RuntimeError(f"Continuous histories differ before branching at {name}")
        refs[action] = trace(run, annotated(run, rows, sensors), action)

    metrics = dict(snapshot=name, variant=variant, **summarize_pair(refs, first, factors, bore))
    if variant != "base":
        return info, diffs, metrics

    # Keep the continuous decision inputs and a compact trace for independent review.
    with (folder/(name+".jsonl")).open("w", encoding="utf-8") as stream:
        for action, (samples, _) in refs.items():
            for row in samples:
                if row["observation"] is not None:
                    stream.write(json.dumps(dict(action=action, observation=row["observation"]),
                                            allow_nan=False)+"\n")
    columns = ("action", "step", "time_s", "cmd_x_m", "cmd_y_m", "cmd_z_m", "x_m", "y_m",
               "depth_m", "constraint_norm_n", "constraint_x_n", "constraint_y_n", "contacts")
    save(folder/(name+".csv"), [{k: r[k] for k in columns} for rows, _ in refs.values() for r in rows])
    snapshot = Snapshot.load(path)
    for order in ("ABA", "BAB"):
        for idx, action in enumerate(order, 1):
            branch = snapshot.restore()
            rows, sensors = drive(branch, action)
            result = trace(branch, annotated(branch, rows, sensors), action)
            detail = compare(f"{order}_{idx}_{action}", refs[action], result)
            diffs.append(dict(snapshot=name, order=order, action=action, index=idx,
                decisions=sum(r["command_update"] for r in result[0]), **detail))
    return info, diffs, metrics


def run(config=CONFIG, workers=4):
    with record_run("replay_suite", Path(config)) as rec:
        cfg = rec.parameters
        cases = cfg["cases"]
        names = [case["name"] for case in cases]
        if (len(set(names)) != 10 or not all(n.isidentifier() for n in names)
                or Counter(c["stage"] for c in cases) !=
                dict(free=2, axis=4, diagonal=2, load=1, unload=1)):
            raise ValueError("Expected ten distinct T20 cases with the planned stages")
        folder = rec.path/"snapshots"
        folder.mkdir()
        jobs = [(cfg, i, c, folder, f"{rec.path.name}/{c['name']}", variant, factors)
                for variant, factors in variants(cfg["plant"]).items() for i, c in enumerate(cases)]
        snapshots, diffs, pairs = [], [], []
        with ProcessPoolExecutor(max_workers=workers) as pool:
            for info, checks, metrics in pool.map(run_case, jobs):
                if info:
                    snapshots.append(info)
                    diffs.extend(checks)
                    save(rec.path/"snapshots.csv", snapshots)
                    save(rec.path/"replay_diff.csv", diffs)
                pairs.append(metrics)
                rec.event("pair", metrics["snapshot"]+" "+metrics["variant"])
        save(rec.path/"pairs.csv", pairs)
        if len(diffs) != 60 or not all(d["equal"] for d in diffs):
            raise RuntimeError("Order check failed, see replay_diff.csv")
        base = {p["snapshot"]: p for p in pairs if p["variant"] == "base"}
        changes = []
        for p in pairs:
            if p["variant"] == "base":
                continue
            for field in MEASURES:
                a, b = base[p["snapshot"]]["delta_"+field], p["delta_"+field]
                changes.append(dict(snapshot=p["snapshot"], variant=p["variant"],
                                    metric=field, delta_base=a, delta_variant=b,
                                    reversed=a*b < 0, zero_changed=(a == 0) != (b == 0)))
        save(rec.path/"sensitivity.csv", changes)
        rec.summary.update(snapshots=len(snapshots), matched=len(diffs), pairs=len(pairs),
            rows=sum(d["rows"] for d in diffs), decisions=sum(d["decisions"] for d in diffs),
            max_state_abs=max(d["max_state_abs"] for d in diffs),
            max_peak_abs_n=max(abs(d["peak_delta_n"]) for d in diffs),
            sign_reversals={f: sum(r["reversed"] for r in changes if r["metric"] == f)
                            for f in MEASURES})
    return rec.path


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=CONFIG)
    parser.add_argument("--workers", type=int, default=4)
    args = parser.parse_args()
    print(run(args.config, args.workers))
