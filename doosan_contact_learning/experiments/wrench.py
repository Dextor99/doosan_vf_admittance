"""T11–T12. Paired contact loads for four world-axis approaches."""
import argparse
import csv
import os
from xml.etree import ElementTree as ET
from pathlib import Path

import mujoco as mj
import numpy as np

from contact_sim.fixture import ChamferBore, StraightBore, positive_number
from contact_sim.frames import insertion_frame
from contact_sim.plant import bore_model_xml, tracking_samples
from contact_sim.wrench import peg_loads
from .approach import validate_config
from .records import ROOT, record_run

CONFIG = ROOT / "configs" / "wrench.json"
TASK = insertion_frame()


def vector(prefix, v, unit):
    return {f"{prefix}{axis}_{unit}": value for axis, value in zip("xyz", v)}


class Table:
    def __init__(self, stream):
        self.stream = stream
        self.writer = None

    def add(self, row):
        if self.writer is None:
            self.writer = csv.DictWriter(self.stream, fieldnames=list(row))
            self.writer.writeheader()
        self.writer.writerow(row)


def collect(name, model, cfg, points_csv, sums_csv):
    history = []

    def measure(m, data, row):
        points, wrist, tip, s, p = peg_loads(m, data)
        if len(points) != data.ncon or np.any(data.efc_type < int(mj.mjtConstraint.mjCNSTR_CONTACT_FRICTIONLESS)):
            raise RuntimeError("Expected only peg-wall contact constraints")
        if abs(tip[2]+m.geom("peg").size[1]-row["z_m"]) > 1e-12:
            raise RuntimeError("Inconsistent pose and solve time")
        key = dict(case=name, step=row["step"], time_s=row["time_s"])
        direct = np.zeros(3)
        for point in points:
            direct += point.load.moment + np.cross(point.position-tip, point.load.force)
            points_csv.add(dict(**key, contact=point.index, geom0=point.geom0, geom1=point.geom1,
                                peg_id=m.geom("peg").id,
                                **vector("normal_01_", data.contact[point.index].frame[:3], "unit"),
                                **vector("w_pos_", point.position, "m"),
                                **vector("w_f", point.load.force, "n"),
                                **vector("w_local_m", point.load.moment, "nm")))
        residual = float(np.linalg.norm(s.force-data.qfrc_constraint))
        torque_error = float(np.linalg.norm(p.moment-direct))
        if not (residual <= 1e-10 and torque_error <= 1e-12):
            raise RuntimeError(f"Load mismatch at {key}")
        task = p.task(TASK)
        result = dict(**key, depth_m=row["depth_m"], contacts=len(points),
                      **vector("w_s_", wrist, "m"), **vector("w_p_", tip, "m"),
                      **vector("w_f", s.force, "n"), **vector("w_s_m", s.moment, "nm"),
                      **vector("w_p_m", p.moment, "nm"), **vector("t_f", task.force, "n"),
                      **vector("t_s_m", TASK.vector_to_task(s.moment), "nm"),
                      **vector("t_p_m", task.moment, "nm"), resistance_n=-task.force[2],
                      **vector("constraint_", data.qfrc_constraint, "n"),
                      force_error_n=residual, tip_moment_error_nm=torque_error)
        sums_csv.add(result)
        history.append(result)

    for _ in tracking_samples(model, cfg, observe_solve=measure):
        pass
    return history


def summarize(name, rows):
    hits = [r for r in rows if r["contacts"]]
    stats = dict(samples=len(rows), contact_samples=len(hits), points=sum(r["contacts"] for r in rows),
                 max_force_error_n=max(r["force_error_n"] for r in rows),
                 max_moment_error_nm=max(r["tip_moment_error_nm"] for r in rows))
    if name == "center":
        if hits:
            raise RuntimeError("Unexpected coaxial contact")
        return stats
    if not hits:
        raise RuntimeError(f"Missing contact for {name}")
    sign = 1 if name[0] == "+" else -1
    lateral = np.array([r[f"w_f{name[1]}_n"] for r in hits])
    axial = np.array([r["resistance_n"] for r in hits])
    stats.update(first_s=hits[0]["time_s"], first_depth_m=hits[0]["depth_m"],
                 first_lateral_n=float(lateral[0]), first_axial_n=float(axial[0]),
                 mean_lateral_n=float(lateral.mean()), mean_axial_n=float(axial.mean()),
                 lateral_reversals=int(np.sum(sign*lateral > 1e-10)),
                 axial_reversals=int(np.sum(axial < -1e-10)))
    if not (sign*lateral[0] < 0 and axial[0] > 0 and sign*lateral.mean() < 0 and axial.mean() > 0):
        raise RuntimeError(f"Unexpected first or mean load direction for {name}")
    return stats


def plot(traces, path):
    os.environ.setdefault("MPLCONFIGDIR", str(ROOT/".tmp"/"matplotlib"))
    from matplotlib.figure import Figure
    fig = Figure(figsize=(11, 6.7))
    grid = fig.subplots(2, 2, sharex=True, sharey="row")
    fig.subplots_adjust(top=.83, bottom=.11, hspace=.22, wspace=.13, left=.1, right=.97)
    fig.text(.065, .93, "T12    |    Mirrored approaches", color="#16344d", fontsize=18, weight="bold")
    for j, axis in enumerate("xy"):
        grid[0,j].set_title(f"World {axis.upper()} offsets")
        for i, key in enumerate((f"w_f{axis}_n", "resistance_n")):
            ax = grid[i,j]
            for sign, colour, style in [("+", "#007e78", "-"), ("-", "#dc6429", "--")]:
                rows = traces[sign+axis]
                ax.plot([r["time_s"] for r in rows], [r[key] for r in rows], style,
                        lw=1.15, color=colour, label=sign+axis.upper())
            ax.grid(color="#dee8ee")
            ax.spines[:].set_visible(False)
            ax.axhline(0, color="#456175", lw=.7)
            if i == 0:
                ax.legend(frameon=False, ncol=2, loc="upper left")
            else:
                ax.set_xlabel("Time (s)")
    grid[0,0].set_ylabel("Signed lateral force (N)")
    grid[1,0].set_ylabel("Axial resistance (N)")
    fig.savefig(path, dpi=145)


def mirror_report(traces, axis):
    plus, minus = (traces[sign+axis] for sign in "+-")
    pairs = [(a, b) for a, b in zip(plus, minus, strict=True) if a["contacts"] and b["contacts"]]
    key = f"w_f{axis}_n"
    return dict(paired_contacts=len(pairs),
                same_sign_steps=[a["step"] for a, b in pairs if a[key]*b[key] > 0],
                peak_lateral_sum_n=max(abs(a[key]+b[key]) for a, b in pairs),
                peak_axial_difference_n=max(abs(a["resistance_n"]-b["resistance_n"]) for a,b in pairs))


def run(config=CONFIG):
    with record_run("wrench", Path(config)) as rec:
        cfg = rec.parameters
        if set(cfg) != {"schema_version","motion","offset_m","segments","axial_m","radial_m","ccd_tolerance"} or cfg["schema_version"] != 1:
            raise ValueError("Expected wrench schema 1")
        motion = cfg["motion"]
        validate_config(motion, bore=True)
        spec = ChamferBore(segments=cfg["segments"], axial_m=cfg["axial_m"], radial_m=cfg["radial_m"])
        positive_number(cfg["ccd_tolerance"], "ccd_tolerance")
        offset = cfg["offset_m"]
        positive_number(offset, "offset_m")
        if not spec.clearance_m < offset < spec.clearance_m + spec.radial_m:
            raise ValueError("Offset must enter chamfer but exceed straight clearance")
        traces = {}
        rec.summary.update(wrist="peg upper face centre", tool="peg lower face centre",
                           separation_m=spec.peg_length_m, cases={})
        with (rec.path/"wrench_points.csv").open("w", newline="") as f, (rec.path/"wrench_sum.csv").open("w", newline="") as g:
            points, sums = Table(f), Table(g)
            for label, fixture, cases in [("straight", StraightBore(), ["center"]),
                                          ("chamfer", spec, ["+x","-x","+y","-y"])]:
                root = ET.fromstring(bore_model_xml(motion, fixture))
                root.find("option").set("ccd_tolerance", str(cfg["ccd_tolerance"]))
                xml = ET.tostring(root, encoding="unicode")
                (rec.path/f"{label}.xml").write_text(xml)
                model = mj.MjModel.from_xml_string(xml)
                for case in cases:
                    params = dict(motion)
                    for k in ("initial_center_world_m", "target_center_world_m"):
                        params[k] = list(motion[k])
                        if case != "center":
                            params[k]["xy".index(case[1])] = offset if case[0] == "+" else -offset
                    traces[case] = collect(case, model, params, points, sums)
                    rec.summary["cases"][case] = summarize(case, traces[case])
                    rec.event("verified", case)
        rec.summary["mirror"] = {axis: mirror_report(traces, axis) for axis in "xy"}
        rec.summary["direction_passed"] = all(
            not (s["axial_reversals"] or s["lateral_reversals"])
            for case, s in rec.summary["cases"].items() if case != "center"
        ) and all(not r["same_sign_steps"] for r in rec.summary["mirror"].values())
        if not rec.summary["direction_passed"]:
            rec.event("direction_check_failed", "See summary.json for reversal counts")
        plot(traces, rec.path/"figures"/"mirror.png")
    return rec.path


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=CONFIG)
    print(run(parser.parse_args().config))
