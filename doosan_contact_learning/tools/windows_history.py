"""Diagnose Linux byte mismatches separately from the strict regression suite."""
import csv
from hashlib import sha256
import json
from tempfile import TemporaryDirectory
from pathlib import Path

import mujoco
import numpy as np

from contact_sim.fixture import StraightBore
from contact_sim.geometry import check_geometry
from experiments import yaw_sequence as yaw
from experiments.v60_replay import BASE
from Gemini.sprint1.src import run_a1 as a1, analyze_a2 as a2, analyze_a3 as a3
from Gemini.sprint1.src import a6_protocol as a6
from Gemini.sprint1.src.a6_evidence import load

ROOT = Path(__file__).resolve().parents[1]


def snapshots():
    cfg = json.loads(yaw.CFG.read_bytes())
    c = next(yaw.design(cfg))
    name = yaw.identity(c, 1)
    labels = {("once","both"):"D", ("retry","none"):"W", ("retry","both"):"retry"}
    with (BASE/"episodes.csv").open() as stream:
        archive = {labels[r["policy"], r["view"]]: r for r in csv.DictReader(stream)
                   if r["parent"] == name and r["cost"] == "60" and (r["policy"], r["view"]) in labels}
    old, = (ROOT/"outputs/yaw_sequence").glob("*/" + name + ".npz")
    result = {}
    with TemporaryDirectory() as temp, np.load(old, allow_pickle=False) as refs:
        rows = yaw.simulate((cfg, c, Path(temp)))
        with np.load(Path(temp)/old.name, allow_pickle=False) as traces:
            for label, r in archive.items():
                s, = [s for s in rows if s["parent"] == name and s["cost"] == 60 and
                      (s["policy"], s["view"]) == (r["policy"], r["view"])]
                a, b = refs[r["digest"]], traces[s["digest"]]
                if sha256(a.tobytes()).hexdigest() != r["digest"] or a.shape != b.shape:
                    raise ValueError("snapshot provenance or length")
                result[label] = dict(equal_fields=all(str(s[k]) == r[k] for k in
                    ("legal", "held", "stable", "reason", "time_ms", "end_ms")),
                    samples=len(a), peak_delta_N=float(s["peak_n"])-float(r["peak_n"]),
                    max_abs_by_column=np.max(np.abs(a-b), axis=0).tolist())
    return result


def d055():
    t, = [t for t in a1.historical() if t.case == "D055" and t.group == "D12"]
    design, delta, turn = a1.setup(t)
    sim = a1.CompliantSimulation(design, 3)
    noise = a1.disturbance(2*t.parent+1)
    if a1.base.probe(sim, noise):
        raise ValueError("probe failure")
    descent = [(r[0], r[3]) for r in design.parts[3].trajectory]
    sim.engage(a1.MODES["K4"], noise, admittance_xy=False)
    a1.base.follow(sim, delta, -turn, 2, noise, descent, align_flat=True, lateral=True)
    raw = a1.trace(sim)
    release = round(sim.design.parts[3].release_s / a1.base.DT)
    row = a1.score(raw, release, t.height, t.clearance, a1.sections(design), t.post)
    with (a1.OUT/"summary.csv").open() as stream:
        original, = [r for r in csv.DictReader(stream)
                     if r["group"] == t.group and r["case"] == t.case and r["mode"] == "K4"]
    return dict(trajectory_equal=sha256(raw.tobytes()).hexdigest() == t.source["sha256"],
                linux=original["reason"], windows=row["reason"],
                peak_delta_N=row["peak_force_N"]-float(original["peak_force_N"]))


def diagnostics():
    geometry = check_geometry(mujoco.MjModel.from_xml_string(StraightBore().xml()))
    yield "fixture", dict(poses=len(geometry), passed=sum(bool(r["passed"]) for r in geometry))
    yield "V60", snapshots()
    yield "A1_D055", d055()
    poses, cameras = [], []
    cohorts = {f.key: a2.cohort(i) for i, f in enumerate(a2.FIXTURES)}
    for r in a2.read_summary():
        p, c = cohorts[r["key"]]
        i = int(r["parent"])
        poses.append(np.abs(p[i] - [r[k] for k in ("x_mm","y_mm","yaw_deg","roll_deg","pitch_deg")]))
        cameras.append(np.abs(c[i] - [r[k] for k in ("camera_x_mm","camera_y_mm","camera_yaw_deg")]))
    yield "A2", dict(rows=len(poses), max_pose_delta=np.max(poses,axis=0).tolist(),
                     max_camera_delta=np.max(cameras,axis=0).tolist())
    delta, changed = [], 0
    for r in a3.load():
        if not r["trigger"]:
            continue
        for tilt, key, flag in [(True,"alpha_bound_deg","covered_azimuth"),
                                (False,"alpha_zero_deg","covered_zero_azimuth")]:
            dz = r["r_max_mm"]*np.sin(a3.TILT) if tilt else 0.
            rho = (a3.EPS_TAU*1000+(abs(a3.Z_MM)+r["r_max_mm"])*a3.EPS_F
                   + dz*(r["measured_fxy_N"]+a3.EPS_F))/r["measured_fz_N"]
            if (rho < r["r_min_mm"]) != (r[key] is not None):
                raise ValueError("angle domain")
            if r[key] is not None:
                angle = float(np.degrees(np.arcsin(rho/r["r_min_mm"])))
                delta.append(abs(angle-r[key]))
                inv = a3.wrap(r["estimated_contact_deg"]-r["true_contact_deg"])
                changed += int((abs(inv)<=angle) != r[flag])
    yield "A3", dict(finite_angles=len(delta), max_delta_deg=max(delta), changed_coverage=changed)
    affected = {r["case"] for r in load("probe_trace.csv") if r.get("first_exclusion")}
    ref = {r["case"]:r for r in load("summary.csv")}
    errors = []
    for j in a6.jobs():
        if a6.key(j) in affected:
            r = ref[a6.key(j)]
            errors.append(np.abs(np.subtract(a6.setup(j)[2].camera,
                              [r["camera_"+k] for k in ("x","y","yaw")])))
    yield "A6", dict(exclusion_cases=len(errors), max_camera_delta=np.max(errors,axis=0).tolist())


if __name__ == "__main__":
    out = ROOT/"outputs/windows_archive_audit"
    out.mkdir(exist_ok=True, parents=True)
    result = {}
    for name, data in diagnostics():
        result[name] = data
        print(name, json.dumps(data, allow_nan=False), flush=True)
    (out/"history.json").write_text(json.dumps(result, indent=2, allow_nan=False), encoding="utf8")
