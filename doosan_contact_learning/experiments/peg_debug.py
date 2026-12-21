"""Static preflight for the straight-bore approach experiment."""
import argparse
import csv
import math
from pathlib import Path

import mujoco
import numpy as np

from contact_sim.frames import measure_insertion
from contact_sim.geometry import CLEARANCE, PLATE_HALF_THICKNESS_M, contacts, model_xml
from .parameters import validate_motion
from .records import ROOT, record_run


DEFAULT_CONFIG = ROOT / "configs" / "peg_debug.json"


def validate_config(cfg):
    validate_motion(cfg, fixture_id="straight_bore_v1", extra_fields={"scan_points"})
    if type(cfg["scan_points"]) is not int or cfg["scan_points"] < 2:
        raise ValueError("scan_points must include both endpoints")
    start = measure_insertion(cfg["initial_center_world_m"])
    target = measure_insertion(cfg["target_center_world_m"])
    if start.depth_m >= 0:
        raise ValueError("Initial tip must be above the plate")
    if not 0 < target.depth_m <= 2 * PLATE_HALF_THICKNESS_M:
        raise ValueError("Target tip must be inside the plate thickness, in metres")
    if math.hypot(*target.tip_world_m[:2]) >= CLEARANCE:
        raise ValueError("Free-passage target must lie within the radial clearance")


def run(config_path=DEFAULT_CONFIG):
    with record_run("peg_debug", Path(config_path)) as record:
        cfg = record.parameters
        validate_config(cfg)
        record.event("validated", cfg["fixture_id"])
        xml = model_xml(timestep_s=cfg["physics_dt_s"])
        (record.path / "model.xml").write_text(xml, encoding="utf-8")
        model = mujoco.MjModel.from_xml_string(xml)
        centers = np.linspace(cfg["initial_center_world_m"], cfg["target_center_world_m"],
                              cfg["scan_points"])
        contact_count = 0
        with (record.path / "samples.csv").open("w", encoding="utf-8", newline="") as stream:
            writer = csv.writer(stream)
            writer.writerow(["index", "x_m", "y_m", "z_m", "tip_z_m", "depth_m", "contacts"])
            for index, center in enumerate(centers):
                pose = measure_insertion(center)
                count = contacts(model, *center)
                writer.writerow([index, *center, pose.tip_world_m[2], pose.depth_m, count])
                contact_count += int(count > 0)
        record.event("static_scan", f"{contact_count}/{len(centers)} poses in contact")
        if contact_count:
            raise ValueError(f"Expected free passage, found contact at {contact_count} poses")
        record.summary.update(
            scope="static_preflight_only", samples=len(centers), contact_poses=contact_count,
            initial_depth_m=measure_insertion(centers[0]).depth_m,
            target_depth_m=measure_insertion(centers[-1]).depth_m,
            physics_steps_per_control=round(cfg["control_dt_s"] / model.opt.timestep),
        )
    return record.path


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=DEFAULT_CONFIG)
    args = parser.parse_args()
    print(run(args.config))


if __name__ == "__main__":
    main()
