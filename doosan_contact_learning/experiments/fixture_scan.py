"""T07 static straight-bore sweeps, including diagonal offsets and seam orientations."""
import argparse
import csv
import math
from pathlib import Path

import mujoco as mj

from contact_sim.fixture import StraightBore, positive_number
from contact_sim.frames import validate_units
from contact_sim.geometry import check_geometry
from .records import ROOT, record_run
from .fixture_plot import plot_fixture

DEFAULT_CONFIG = ROOT / "configs" / "fixture_scan.json"


def variants(cfg):
    if set(cfg) != {"schema_version", "fixture_id", "units", "dimensions",
                    "segment_counts", "depth_step_m"}:
        raise ValueError("Unexpected straight-bore configuration fields")
    if (type(cfg["schema_version"]) is not int or cfg["schema_version"] != 1
            or cfg["fixture_id"] != "straight_bore_v1"):
        raise ValueError("Expected straight_bore_v1, schema 1")
    validate_units(cfg["units"])
    dims = cfg["dimensions"]
    if not isinstance(dims, dict) or set(dims) != {
            "peg_radius_m", "peg_length_m", "bore_radius_m", "plate_thickness_m", "wall_m"}:
        raise ValueError("Expected five fixture dimensions in metres")
    counts = cfg["segment_counts"]
    if (not isinstance(counts, list) or not counts or any(type(n) is not int or n < 3 for n in counts)
            or len(set(counts)) != len(counts)):
        raise ValueError("Specify distinct integer segment counts, each at least three")
    step = cfg["depth_step_m"]
    positive_number(step, "depth_step_m")
    result = {}
    for n in counts:
        for phase, angle in (("face", 0.), ("seam", math.pi/n)):
            spec = StraightBore(**dims, segments=n, rotation_rad=angle)
            if step > spec.plate_thickness_m:
                raise ValueError("Depth step exceeds plate thickness")
            result[f"bore_{n}_{phase}"] = spec
    return result


def sweeps(model, spec, step):
    """Probe independent stationary poses. At exact tangency, log without grading."""
    data = mj.MjData(model)
    peg = model.geom("peg").id
    walls = {model.geom(f"wall_{i}").id for i in range(spec.segments)}
    depths = [-.003] + [i*step for i in range(1-math.ceil(.003/step),
                                             math.ceil(spec.plate_thickness_m/step))]
    depths.append(spec.plate_thickness_m)
    for ratio in (0, .8, 1.2, 2.):
        distance = ratio * spec.clearance_m
        for k in range(8 if ratio else 1):
            angle = k * math.pi / 4
            x, y = distance * math.cos(angle), distance * math.sin(angle)
            seen = False
            for depth in depths:
                mj.mj_resetData(model, data)
                data.qpos[:] = x, y, spec.center_z(depth)
                mj.mj_forward(model, data)
                if data.warning.number.any():
                    raise RuntimeError("MuJoCo warning during static contact solve")
                wall_ids, points = set(), []
                penetration = 0.
                for contact in data.contact:
                    a, b = map(int, contact.geom)
                    wall = b if a == peg else a
                    if peg not in (a, b) or wall not in walls:
                        raise RuntimeError("Unexpected collision pair")
                    wall_ids.add(wall)
                    points.append(tuple(float(v) for v in contact.pos))
                    penetration = max(penetration, -float(contact.dist))
                hit = bool(points)
                tangent = depth == 0 and ratio > 1
                expected = ratio > 1 and depth > 0
                yield dict(segments=spec.segments, rotation_rad=spec.rotation_rad,
                           offset_ratio=ratio, direction_rad=angle,
                           x_m=x, y_m=y, z_m=float(data.qpos[2]), depth_m=depth,
                           contacts=len(points), peg_id=peg, wall_ids=" ".join(map(str, sorted(wall_ids))),
                           penetration_m=penetration, first_hit=hit and not seen,
                           expected_contact=None if tangent else expected,
                           passed=None if tangent else hit == expected), points
                seen |= hit


def scan(record, name, spec, stream):
    xml = spec.xml()
    (record.path / f"{name}.xml").write_text(xml)
    model = mj.MjModel.from_xml_string(xml)
    stats = dict(samples=0, failed=0, tangent=0, hits=0, first_hits=0, max_penetration_m=0.)
    plot_data = []
    first_depths = []
    step = record.parameters["depth_step_m"]
    writer = None
    for row, points in sweeps(model, spec, step):
        if writer is None:
            writer = csv.DictWriter(stream, fieldnames=["model", *row])
            if not stream.tell():
                writer.writeheader()
        writer.writerow(dict(model=name, **row))
        stats["samples"] += 1
        stats["failed"] += row["passed"] is False
        stats["tangent"] += row["passed"] is None
        stats["hits"] += bool(points)
        stats["max_penetration_m"] = max(stats["max_penetration_m"], row["penetration_m"])
        if row["first_hit"]:
            first_depths.append(row["depth_m"])
        if row["offset_ratio"] == 1.2 and row["direction_rad"] == math.pi/4:
            plot_data.append((row, points))
    stats["first_hits"] = len(first_depths)
    stats["first_sample_depth_range_m"] = [min(first_depths), max(first_depths)] if first_depths else []
    record.event("scanned", name)
    return stats, plot_data


def run(config_path=DEFAULT_CONFIG):
    with record_run("fixture_scan", Path(config_path)) as record:
        specs = variants(record.parameters)
        baseline = check_geometry(mj.MjModel.from_xml_string(StraightBore().xml()))
        with (record.path / "baseline.csv").open("w", newline="") as stream:
            writer = csv.DictWriter(stream, fieldnames=baseline[0])
            writer.writeheader()
            writer.writerows(baseline)
        record.summary.update(baseline_passed=sum(r["passed"] for r in baseline),
                              clearance_m=next(iter(specs.values())).clearance_m, variants={})
        results = record.summary["variants"]
        with (record.path / "fixture_scan.csv").open("w", newline="") as stream:
            for name, spec in specs.items():
                results[name], plot_data = scan(record, name, spec, stream)
                if len(results) == 1:
                    plot_fixture(spec, plot_data, record.path / "figures" / "fixture.png")
        if record.summary["baseline_passed"] != 49 or any(r["failed"] for r in results.values()):
            raise RuntimeError("Unexpected contact classification, inspect baseline.csv and fixture_scan.csv")
    return record.path


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=DEFAULT_CONFIG)
    print(run(parser.parse_args().config))
