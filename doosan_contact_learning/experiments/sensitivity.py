"""T13 numerical sensitivity of the position-controlled chamfer approach."""
import argparse
from concurrent.futures import ProcessPoolExecutor
import csv
from itertools import product
import math
import os
from pathlib import Path
from xml.etree import ElementTree as ET

import mujoco as mj
import numpy as np

from contact_sim.fixture import ChamferBore, positive_number
from contact_sim.plant import bore_model_xml, tracking_samples
from .approach import validate_config
from .records import ROOT, record_run

CONFIG = ROOT / "configs" / "sensitivity.json"
AXES = ("+x", "-x", "+y", "-y")
FACTORS = ("dt_s", "segments", "orientation", "ccd_tolerance")


def settings(cfg, *, single_tolerance=False):
    if set(cfg) != {"schema_version", "motion", "axial_m", "radial_m", "offset_m",
                    "steps_s", "segments", "tolerances"} or cfg["schema_version"] != 1:
        raise ValueError("Expected sensitivity config version 1")
    for field in ("steps_s", "segments", "tolerances"):
        values = cfg[field]
        minimum = 1 if single_tolerance and field == "tolerances" else 2
        if not isinstance(values, list) or len(values) < minimum:
            raise ValueError(f"Need at least {minimum} settings for {field}")
        for value in values:
            positive_number(value, field)
        if len(set(values)) != len(values):
            raise ValueError(f"Duplicate {field}")
    validate_config(cfg["motion"], bore=True)
    for dt in cfg["steps_s"]:
        validate_config(dict(cfg["motion"], physics_dt_s=dt), bore=True)
    positive_number(cfg["offset_m"], "offset_m")
    for n in cfg["segments"]:
        spec = ChamferBore(segments=n, axial_m=cfg["axial_m"], radial_m=cfg["radial_m"])
        if not (spec.clearance_m < cfg["offset_m"]*math.cos(math.pi/n)
                and cfg["offset_m"] < spec.clearance_m+spec.radial_m):
            raise ValueError("Need clear entry followed by contact at face and seam")
    return list(product(sorted(cfg["steps_s"], reverse=True), sorted(cfg["segments"]),
                        ("face", "seam"), sorted(cfg["tolerances"], reverse=True)))


def metrics(rows, case, dt):
    """Left endpoint quadrature for each Euler interval. Last row is diagnostic only."""
    sign = 1 if case[0] == "+" else -1
    axis = case[1]
    hits = [r for r in rows if r["contacts"]]
    if not hits:
        raise RuntimeError(f"Missing contact for {case}")
    first = hits[0]
    peak = max(rows, key=lambda r: r["constraint_norm_n"])
    f = np.array([[r[f"constraint_{a}_n"] for a in "xyz"] for r in rows])
    inward = -sign*f[:, "xy".index(axis)]
    lateral = np.hypot(f[:,0], f[:,1])
    if not np.isfinite(f).all():
        raise RuntimeError("Nonfinite constraint force")
    return dict(case=case, steps=len(rows)-1, stop="duration", first_s=first["time_s"],
                first_depth_m=first["depth_m"], max_penetration_m=max(r["penetration_m"] for r in rows),
                peak_n=peak["constraint_norm_n"], peak_time_s=peak["time_s"],
                peak_depth_m=peak["depth_m"], contacts_at_peak=peak["contacts"],
                peak_geom_pairs=peak["geom_pairs"], lateral_peak_n=float(max(lateral)),
                axial_peak_n=float(max(f[:,2])), contact_samples=len(hits),
                axial_impulse_ns=float(f[:-1,2].sum()*dt),
                inward_impulse_ns=float(inward[:-1].sum()*dt),
                lateral_abs_impulse_ns=float(lateral[:-1].sum()*dt),
                force_norm_integral_ns=float(np.linalg.norm(f[:-1],axis=1).sum()*dt),
                outward_samples=int(np.sum(inward < -1e-10)), axial_reversals=int(np.sum(f[:,2] < -1e-10)),
                final_depth_m=rows[-1]["depth_m"])


def approach_setup(cfg, factors, case):
    """Use an axis label or an explicit initial and target XY offset in world metres."""
    dt, n, phase, tol = factors
    spec = ChamferBore(segments=n, rotation_rad=0 if phase=="face" else math.pi/n,
                       axial_m=cfg["axial_m"], radial_m=cfg["radial_m"])
    motion = dict(cfg["motion"], physics_dt_s=dt)
    for key in ("initial_center_world_m", "target_center_world_m"):
        pos = list(motion[key])
        if isinstance(case, str):
            pos["xy".index(case[1])] = cfg["offset_m"] * (1 if case[0]=="+" else -1)
        else:
            pos[:2] = case
        motion[key] = pos
    root = ET.fromstring(bore_model_xml(motion, spec))
    root.find("option").set("ccd_tolerance", str(tol))
    return motion, ET.tostring(root, encoding="unicode")


def simulate(job):
    cfg, factors, case = job
    dt = factors[0]
    motion, xml = approach_setup(cfg, factors, case)
    model = mj.MjModel.from_xml_string(xml)
    rows = list(tracking_samples(model, motion, contact_details=True))
    return {**dict(zip(FACTORS, factors)), **metrics(rows, case, dt)}


def compare(rows, grid):
    """Match adjacent settings along one factor only, with the second as reference."""
    result = []
    index = {tuple(row[k] for k in FACTORS)+(row["case"],): row for row in rows}
    for i, factor in enumerate(FACTORS):
        values = list(dict.fromkeys(g[i] for g in grid))
        for a, b in zip(values, values[1:]):
            for key, left in index.items():
                if key[i] != a:
                    continue
                right = index[key[:i]+(b,)+key[i+1:]]
                diff = {k: left[k] for k in (*FACTORS, "case")}
                diff.update(factor=factor, reference=b)
                for field in ("first_s","first_depth_m","peak_n","max_penetration_m","axial_impulse_ns",
                              "inward_impulse_ns","lateral_abs_impulse_ns","final_depth_m"):
                    diff["delta_"+field] = left[field] - right[field]
                relative = abs(diff["delta_peak_n"])/right["peak_n"] if right["peak_n"] > 1e-10 else None
                diff.update(peak_relative=relative,
                            peak_flag=relative > .05 if relative is not None else abs(diff["delta_peak_n"])>1e-10,
                            depth_flag=abs(diff["delta_final_depth_m"])>.00005,
                            stop_changed=left["stop"] != right["stop"])
                result.append(diff)
    return result


def save(path, rows):
    with path.open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def run(config=CONFIG, workers=4):
    with record_run("sensitivity", Path(config)) as rec:
        cfg = rec.parameters
        grid = settings(cfg)
        jobs = [(cfg, factors, case) for factors in grid for case in AXES]
        with ProcessPoolExecutor(max_workers=workers) as pool:
            rows = []
            for row in pool.map(simulate, jobs):
                rows.append(row)
                if len(rows)%16 == 0:
                    rec.event("progress", f"{len(rows)}/{len(jobs)}")
        save(rec.path/"sensitivity.csv", rows)
        pairs = compare(rows, grid)
        save(rec.path/"comparisons.csv", pairs)
        report = {}
        for factor in FACTORS:
            subset = [r for r in pairs if r["factor"] == factor]
            report[factor] = dict(pairs=len(subset), peak_flags=sum(r["peak_flag"] for r in subset),
                                  depth_flags=sum(r["depth_flag"] for r in subset),
                                  stop_changes=sum(r["stop_changed"] for r in subset),
                                  max_depth_delta_m=max(abs(r["delta_final_depth_m"]) for r in subset),
                                  max_peak_delta_n=max(abs(r["delta_peak_n"]) for r in subset))
        rec.summary.update(trajectories=len(rows), steps=sum(r["steps"] for r in rows),
                           screening=report, outward_samples_by_tolerance={
                               str(t):sum(r["outward_samples"] for r in rows if r["ccd_tolerance"]==t)
                               for t in cfg["tolerances"]})
        from .sensitivity_plot import draw
        draw(rows, rec.path/"figures"/"sensitivity.png")
    return rec.path


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=CONFIG)
    parser.add_argument("--workers", type=int, default=4)
    args = parser.parse_args()
    print(run(args.config, args.workers))
