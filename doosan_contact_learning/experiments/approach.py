"""Run free-space or paired coaxial position servos and record world-frame tracking signals."""
import argparse
import csv
import json
from dataclasses import asdict
from itertools import zip_longest
import math
from pathlib import Path

import mujoco
import numpy as np

from contact_sim.fixture import StraightBore
from contact_sim.frames import measure_insertion
from contact_sim.plant import bore_model_xml, free_model_xml, tracking_samples
from .coaxial import BORE_CONFIG, compare, plot_pair, validate_coaxial
from .parameters import validate_motion
from .records import ROOT, record_run
from .tracking_plot import plot_tracking


DEFAULT_CONFIG = ROOT / "configs" / "approach_free.json"


def validate_config(cfg, *, bore=False):
    servo_fields = {"mass_kg", "kp_n_m", "kd_ns_m"}
    validate_motion(cfg, fixture_id="straight_bore_v1" if bore else "free_space_v1", extra_fields=servo_fields)
    for name in servo_fields:
        value = cfg[name]
        if type(value) not in (int, float) or not math.isfinite(value) or value <= 0:
            raise ValueError(f"{name} must be positive and finite")
    for key in ("initial_center_world_m", "target_center_world_m"):
        measure_insertion(cfg[key])
    if bore:
        validate_coaxial(cfg)


def summarize(rows):
    errors = np.array([r["error_m"] for r in rows])
    hold_start = next(i for i, r in enumerate(rows) if r["phase"] == "hold")
    last = rows[-1]
    return dict(
        scope="free_space_tracking", steps=last["step"], samples=len(rows),
        duration_s=last["time_s"], command_updates=sum(r["command_update"] for r in rows),
        initial_center_z_m=rows[0]["z_m"], final_center_z_m=last["z_m"],
        initial_depth_m=rows[0]["depth_m"], final_depth_m=last["depth_m"],
        peak_error_m=float(errors.max()), peak_error_time_s=rows[errors.argmax()]["time_s"],
        rms_error_m=float(np.sqrt(np.mean(errors**2))),
        peak_path_error_m=max(r["path_error_m"] for r in rows),
        hold_start_error_m=rows[hold_start]["error_m"], final_error_m=last["error_m"],
        peak_speed_m_s=max(math.hypot(r["vx_m_s"], r["vy_m_s"], r["vz_m_s"]) for r in rows),
        final_speed_m_s=math.hypot(last["vx_m_s"], last["vy_m_s"], last["vz_m_s"]),
        contact_samples=sum(r["contacts"] > 0 for r in rows),
        peak_constraint_n=max(r["constraint_norm_n"] for r in rows),
    )


def run(config_path=DEFAULT_CONFIG):
    with record_run("approach_free", Path(config_path)) as record:
        cfg = record.parameters
        validate_config(cfg)
        xml = free_model_xml(cfg)
        (record.path / "model.xml").write_text(xml, encoding="utf-8")
        model = mujoco.MjModel.from_xml_string(xml)
        record.event("model_loaded", cfg["fixture_id"])
        rows = []
        with (record.path / "samples.csv").open("w", encoding="utf-8", newline="") as stream:
            for row in tracking_samples(model, cfg):
                if not rows:
                    writer = csv.DictWriter(stream, fieldnames=list(row))
                    writer.writeheader()
                if row["phase"] == "hold" and rows[-1]["phase"] == "move":
                    record.event("hold", f'simulation time {row["time_s"]} s')
                writer.writerow(row)
                rows.append(row)
                if row["contacts"] or row["constraint_norm_n"] != 0:
                    raise RuntimeError(f'Unexpected free-space constraint at step {row["step"]}')
        record.summary.update(summarize(rows))
        record.event("trajectory_complete", f'{len(rows)} samples')
        plot_tracking(rows, cfg, record.path / "figures" / "tracking.png")
    return record.path


def run_pair(path=BORE_CONFIG):
    with record_run("approach_bore", Path(path)) as rec:
        cfg = rec.parameters
        validate_config(cfg, bore=True)
        models = []
        for filename, xml in (("model.xml", bore_model_xml(cfg)), ("free.xml", free_model_xml(cfg))):
            (rec.path / filename).write_text(xml)
            models.append(mujoco.MjModel.from_xml_string(xml))
        m = models[0]
        settings = dict(fixture=asdict(StraightBore()), gravity=m.opt.gravity.tolist(),
                        solver=mujoco.mjtSolver(m.opt.solver).name, damping=m.dof_damping.tolist(),
                        mass_kg=float(m.body("peg").mass[0]))
        for name in ("wall_0", "peg"):
            g = m.geom(name)
            settings[name] = {k: getattr(g, k).tolist() for k in
                              ("friction", "solref", "solimp", "condim", "margin", "gap")}
        (rec.path / "physics.json").write_text(json.dumps(settings, indent=2)+"\n")
        rows = []
        with (rec.path / "tracking.csv").open("w", newline="") as f:
            for a, b in zip_longest(*(tracking_samples(model, cfg) for model in models)):
                if a is None or b is None:
                    raise RuntimeError("Unequal trajectory lengths")
                row = compare(a, b)
                if not rows:
                    writer = csv.DictWriter(f, fieldnames=row)
                    writer.writeheader()
                writer.writerow(row)
                rows.append(row)
                if any(r["contacts"] or r["constraint_norm_n"] != 0 for r in (a, b)):
                    raise RuntimeError(f'Unexpected contact or constraint at step {a["step"]}')
                if max(row["position_gap_m"], abs(row["delta_depth_m"]), row["velocity_gap_m_s"]) > 1e-12:
                    raise RuntimeError(f'Trajectory divergence at step {a["step"]}')
        entry = next((r for r in rows if r["depth_m"] >= 0), None)
        if entry is None or rows[-1]["depth_m"] <= 0 or rows[-1]["error_m"] > 1e-6:
            raise RuntimeError("Peg did not enter and settle within 1 micrometre of target")
        rec.summary.update(summarize(rows))
        rec.summary.update(scope="coaxial_vs_free", first_inside_sample_s=entry["time_s"],
                           peak_depth_gap_m=max(abs(r["delta_depth_m"]) for r in rows),
                           peak_position_gap_m=max(r["position_gap_m"] for r in rows),
                           peak_velocity_gap_m_s=max(r["velocity_gap_m_s"] for r in rows))
        rec.event("paired_trajectory_complete", str(len(rows)))
        plot_pair(rows, cfg, rec.path / "figures" / "comparison.png")
    return rec.path


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path)
    parser.add_argument("--bore", action="store_true", help="Run T08 paired straight-bore comparison")
    args = parser.parse_args()
    print(run_pair(args.config or BORE_CONFIG) if args.bore else run(args.config or DEFAULT_CONFIG))


if __name__ == "__main__":
    main()
