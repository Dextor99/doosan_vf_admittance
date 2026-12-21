"""T15 paired MuJoCo approaches with and without lateral force feedback."""
import argparse
from concurrent.futures import ProcessPoolExecutor
import math
from pathlib import Path

import mujoco as mj

from contact_sim.admittance import AdmittanceConfig, LateralAdmittance
from contact_sim.plant import tracking_samples
from .records import ROOT, record_run
from .sensitivity import AXES, FACTORS, approach_setup, compare, metrics, save, settings

CONFIG = ROOT / "configs" / "closed_loop.json"
MEASURES = ("lateral_peak_n", "lateral_abs_impulse_ns", "axial_impulse_ns",
            "peak_n", "max_penetration_m", "final_depth_m", "final_radius_m")


def grid_for(cfg):
    base = dict(cfg)
    control = AdmittanceConfig(**base.pop("controller"))
    base["tolerances"] = [base.pop("ccd_tolerance")]
    grid = settings(base, single_tolerance=True)
    if control.period_s != base["motion"]["control_dt_s"]:
        raise ValueError("Feedback and servo command periods must agree")
    return grid


def pair(job):
    cfg, factors, case, folder, example = job
    motion, xml = approach_setup(cfg, factors, case)
    model = mj.MjModel.from_xml_string(xml)
    key = dict(zip(FACTORS, factors))
    dt = factors[0]
    control = LateralAdmittance(AdmittanceConfig(**cfg["controller"]))
    results, commands = [], []
    for mode, admittance in (("off", None), ("on", control)):
        rows = list(tracking_samples(model, motion, contact_details=True, admittance=admittance))
        result = dict(**key, mode=mode, **metrics(rows, case, dt))
        updates = [row for row in rows if row["command_update"]]
        result["final_radius_m"] = math.hypot(rows[-1]["x_m"], rows[-1]["y_m"])
        for limit in ("offset_limit", "speed_limit"):
            result[limit + "_cycles"] = sum(bool(r.get(limit+"_x") or r.get(limit+"_y")) for r in updates)
        results.append(result)
        if example:
            save(folder/f"trace_{mode}.csv", rows)
        if mode == "off":
            baseline = rows
            continue
        for a, b in zip(baseline, rows, strict=True):
            if any(a[k] != b[k] for k in ("time_s", "ref_x_m", "ref_y_m", "ref_z_m", "cmd_z_m")):
                raise RuntimeError("Unmatched reference or axial command")
        for row in updates:
            commands.append(dict(**key, case=case, **row))
    off, on = results
    if off["first_s"] != on["first_s"] or off["first_depth_m"] != on["first_depth_m"]:
        raise RuntimeError("Unexpected motion difference before first contact")
    comparison = dict(**key, case=case, first_s=off["first_s"])
    for name in MEASURES:
        comparison["off_"+name] = off[name]
        comparison["on_"+name] = on[name]
        comparison["delta_"+name] = on[name]-off[name]
    if example:
        (folder/"model.xml").write_text(xml)
    return results, comparison, commands


def summarize(pairs, refinements):
    summary = dict(pairs=len(pairs), trajectories=2*len(pairs))
    for metric in MEASURES:
        values = [p["delta_"+metric] for p in pairs]
        summary["delta_"+metric] = dict(min=min(values), max=max(values))
    for metric in ("lateral_peak_n", "lateral_abs_impulse_ns", "axial_impulse_ns"):
        reduction = [-p["delta_"+metric]/p["off_"+metric] for p in pairs
                     if p["off_"+metric] > 1e-10]
        if reduction:
            summary["reduction_"+metric] = dict(min=min(reduction), max=max(reduction))
    for mode in ("off", "on"):
        group = [r for r in refinements if r["mode"] == mode]
        summary["step_check_"+mode] = dict(
            pairs=len(group), peak_flags=sum(r["peak_flag"] for r in group),
            max_depth_change_m=max(abs(r["delta_final_depth_m"]) for r in group),
            max_lateral_impulse_change_ns=max(abs(r["delta_lateral_abs_impulse_ns"]) for r in group))
    return summary


def run(config=CONFIG, workers=4):
    with record_run("closed_loop", Path(config)) as rec:
        cfg = rec.parameters
        grid = grid_for(cfg)
        jobs = [(cfg, factors, case, rec.path, factors == grid[0] and case == "+x")
                for factors in grid for case in AXES]
        rows, pairs, commands = [], [], []
        with ProcessPoolExecutor(max_workers=workers) as pool:
            for result, comparison, updates in pool.map(pair, jobs):
                rows.extend(result)
                pairs.append(comparison)
                commands.extend(updates)
                if len(pairs) % 4 == 0:
                    rec.event("progress", f"{len(pairs)}/{len(jobs)}")
        save(rec.path/"metrics.csv", rows)
        save(rec.path/"pairs.csv", pairs)
        save(rec.path/"commands.csv", commands)
        refinements = []
        for mode in ("off", "on"):
            group = [r for r in rows if r["mode"] == mode]
            refinements.extend(dict(mode=mode, **r) for r in compare(group, grid) if r["factor"] == "dt_s")
        save(rec.path/"steps.csv", refinements)
        rec.summary.update(summarize(pairs, refinements))
        rec.summary["example"] = dict(zip(FACTORS, grid[0]), case="+x")
        from .closed_loop_plot import draw
        draw(rec.path, pairs)
    return rec.path


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=CONFIG)
    parser.add_argument("--workers", type=int, default=4)
    args = parser.parse_args()
    print(run(args.config, args.workers))
