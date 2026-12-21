"""T09 chamfer geometry and first-contact checks, SI units."""
import argparse
import csv
from dataclasses import asdict
from math import ceil, cos, pi, sin
from pathlib import Path

import mujoco as mj

from contact_sim.fixture import ChamferBore, StraightBore
from contact_sim.plant import bore_model_xml, tracking_samples
from .approach import validate_config
from .fixture_scan import variants
from .records import ROOT, record_run

DEFAULT_CONFIG = ROOT / "configs" / "chamfer_scan.json"


def fixtures(cfg):
    base = dict(cfg)
    if base.pop("fixture_id") != "chamfer_bore_v1":
        raise ValueError("Expected chamfer_bore_v1")
    motion = base.pop("motion")
    validate_config(motion)
    if any(motion[k][:2] != [0, 0] for k in ("initial_center_world_m", "target_center_world_m")):
        raise ValueError("The motion template must be centred before adding scan offsets")
    reference = StraightBore()
    if not (motion["initial_center_world_m"][2] > reference.center_z(0) and
            reference.center_z(reference.plate_thickness_m) <= motion["target_center_world_m"][2]
            < reference.center_z(cfg["axial_m"])):
        raise ValueError("Expected a path from above the plate into the straight portion")
    axial, radial = base.pop("axial_m"), base.pop("radial_m")
    specs = {}
    for name, straight in variants(dict(base, fixture_id="straight_bore_v1")).items():
        s = ChamferBore(**asdict(straight), axial_m=axial, radial_m=radial)
        if any(getattr(s, k) != getattr(reference, k) for k in
               ("peg_radius_m", "peg_length_m", "plate_thickness_m")):
            raise ValueError("T09 requires T06 peg and entry plane dimensions")
        if radial <= s.clearance_m or cfg["depth_step_m"] > axial/10:
            raise ValueError("Need a clear entrance at 2c and a resolved chamfer")
        specs[name.replace("bore", "chamfer")] = s
    return specs


def probe_rows(spec, model, step):
    d = mj.MjData(model)
    peg = model.geom("peg").id
    depths = [-.003] + [k*step for k in range(ceil(spec.axial_m/step))]
    depths += [spec.axial_m, spec.axial_m+min(step, (spec.plate_thickness_m-spec.axial_m)/2),
               (spec.axial_m+spec.plate_thickness_m)/2, spec.plate_thickness_m]
    for ratio in (0., .8, 1.2, 2.):
        offset = ratio*spec.clearance_m
        for k in range(8 if ratio else 1):
            a = k*pi/4
            x, y = offset*cos(a), offset*sin(a)
            expected = spec.first_depth(offset, a)
            seen = False
            for depth in depths:
                mj.mj_resetData(model, d)
                d.qpos[:] = x, y, spec.center_z(depth)
                mj.mj_forward(model, d)
                if d.warning.number.any():
                    raise RuntimeError("Static solve warning")
                walls = set()
                for c in d.contact:
                    if peg not in c.geom:
                        raise RuntimeError("Unexpected collision")
                    walls.update(int(v) for v in c.geom if v != peg)
                hit = d.ncon > 0
                tangent = expected is not None and abs(depth-expected) < 1e-12
                passed = None if tangent else hit == (expected is not None and depth > expected)
                yield dict(offset_ratio=ratio, direction_rad=a, x_m=x, y_m=y, depth_m=depth,
                           predicted_depth_m=expected, first_hit=hit and not seen, contacts=d.ncon,
                           peg_id=peg, wall_ids=" ".join(map(str, sorted(walls))),
                           penetration_m=max([0.] + [-float(c.dist) for c in d.contact]),
                           passed=passed), d.contact.pos.copy()
                seen |= hit


def approach_rows(spec, cfg, folder, name):
    xml = bore_model_xml(cfg, spec)
    (folder / f"{name}_servo.xml").write_text(xml)
    model = mj.MjModel.from_xml_string(xml)
    for ratio in (0., .8, 1.2, 2.):
        motion = dict(cfg)
        for key in ("initial_center_world_m", "target_center_world_m"):
            motion[key] = [ratio*spec.clearance_m, 0., cfg[key][2]]
        for row in tracking_samples(model, motion, contact_details=True):
            yield dict(model=name, offset_ratio=ratio, **row)


def write_rows(stream, rows):
    writer = None
    for row in rows:
        if writer is None:
            writer = csv.DictWriter(stream, fieldnames=list(row))
            if not stream.tell():
                writer.writeheader()
        writer.writerow(row)


def run(config_path=DEFAULT_CONFIG):
    from .chamfer_plot import draw, plot_forces
    with record_run("chamfer_scan", Path(config_path)) as rec:
        specs = fixtures(rec.parameters)
        step = rec.parameters["depth_step_m"]
        stats = rec.summary["variants"] = {}
        failures = []
        curves = {}
        with (rec.path/"fixture_scan.csv").open("w", newline="") as static, (rec.path/"approach.csv").open("w", newline="") as dynamic:
            for name, spec in specs.items():
                xml = spec.xml()
                (rec.path/f"{name}.xml").write_text(xml)
                model = mj.MjModel.from_xml_string(xml)
                samples = list(probe_rows(spec, model, step))
                rows = [dict(model=name, **r) for r, _ in samples]
                write_rows(static, rows)
                if not stats:
                    draw(spec, samples, rec.path/"figures"/"chamfer.png")
                first = [r for r in rows if r["first_hit"]]
                summary = stats[name] = dict(samples=len(rows), tangent=sum(r["passed"] is None for r in rows),
                    failed=sum(r["passed"] is False for r in rows), first_hits=len(first), offsets={})
                if summary["failed"] or len(first) != 16:
                    failures.append(name)
                trajectory = list(approach_rows(spec, rec.parameters["motion"], rec.path, name))
                write_rows(dynamic, trajectory)
                for ratio in (0., .8, 1.2, 2.):
                    depths = [r["depth_m"] for r in first if r["offset_ratio"] == ratio]
                    path = [r for r in trajectory if r["offset_ratio"] == ratio]
                    hits = [r for r in path if r["contacts"]]
                    if bool(hits) != (ratio > 1) or len(depths) != (8 if ratio > 1 else 0):
                        failures.append(f"{name} {ratio}")
                    if hits:
                        first_hit = hits[0]
                        predicted = spec.first_depth(ratio*spec.clearance_m, 0)
                        if not (first_hit["constraint_x_n"] < 0 < first_hit["constraint_z_n"]
                                and predicted - 1e-9 <= first_hit["depth_m"]
                                and path[first_hit["step"]-1]["depth_m"] <= predicted + 1e-9):
                            failures.append(f"{name} {ratio} first contact")
                    if ratio == 1.2:
                        curves[name] = path
                    summary["offsets"][str(ratio)] = dict(
                        predicted_face_or_seam_m=spec.first_depth(ratio*spec.clearance_m, 0),
                        first_force_xz_n=[hits[0]["constraint_x_n"], hits[0]["constraint_z_n"]] if hits else [],
                        first_geom_pairs=hits[0]["geom_pairs"] if hits else "",
                        static_first_range_m=[min(depths), max(depths)] if depths else [],
                        dynamic_first_depth_m=hits[0]["depth_m"] if hits else None,
                        dynamic_first_s=hits[0]["time_s"] if hits else None,
                        dynamic_peak_n=max(r["constraint_norm_n"] for r in path),
                        dynamic_peak_penetration_m=max(r["penetration_m"] for r in path),
                        final_depth_m=path[-1]["depth_m"], final_x_m=path[-1]["x_m"])
                rec.event("scanned", name)
        plot_forces(curves, rec.path/"figures"/"forces.png")
        if failures:
            raise RuntimeError(f"Check contact results for {failures}")
    return rec.path


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=DEFAULT_CONFIG)
    print(run(parser.parse_args().config))
