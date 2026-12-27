"""Build the compact A5 ledgers and check common observations, gates and endpoints."""
import csv
import pickle
from itertools import product

import numpy as np

from scipy.spatial.transform import Rotation

from .a2_geometry import endpoints, geometry, tolerance
from .a2_control import follow
from .a4_probe import digest, trace
from .a5_closed import long_noise
from .run_a2 import disturbance
from .a4_evidence import group, write_csv
from .a4_protocol import ENDPOINTS
from .a4_witness import conflict
from .a5_audit import contains
from .a5_grid import PHASES, classify
from .a5_multipoint import project
from .a5_protocol import (ANGLES, CAL, CONTROLS, FUSION, GROUPS, LOCAL, OUT, RADII, REGIMES,
                          XJC, camera, jobs, name, observations, read, visual)


def convert(s):
    if s == "":
        return None
    if s in ("True", "False"):
        return s == "True"
    try:
        x = float(s)
    except ValueError:
        return s
    if not np.isfinite(x):
        raise ValueError("nonfinite value")
    return x


def load(filename):
    with (OUT/filename).open() as stream:
        return [{k:convert(v) for k,v in r.items()} for r in csv.DictReader(stream)]


def distribution(cell):
    return {p: sum(r["phase"] == p for r in cell) for p in PHASES}


def phases(rows):
    result = []
    cells = group(rows, "group", "radius", "angle", "budget", "method")
    for g, r, a, b, m in product(GROUPS.values(), RADII, ANGLES, (CAL, XJC), FUSION):
        cell = cells[g, r, a, b, m]
        counts = distribution(cell)
        n = len(cell)
        if (sum(counts.values()) != n or n != (48 if g=="D13" else 32)
                or len(group(cell, "case")) != n):
            raise ValueError("incomplete grid")
        reasons = {k:sum(v["cause"] == k for v in cell)
                   for k in ("empty_joint", "yaw_envelope", "translation")}
        if sum(reasons.values()) != counts["V"]:
            raise ValueError("phase V accounting")
        result.append(dict(group=g, radius=r, angle=a, budget=b, method=m, n=n, **counts,
                           **{p+"_rate":v/n for p,v in counts.items()}, **reasons,
                           IV_frame_retained=sum(v.get("iv_kept",False) for v in cell),
                           empty_with_visual_solution=sum(v["cause"]=="empty_joint" and v["vision"]
                                                          for v in cell),
                           visual_feasible=sum(v["vision"] for v in cell),
                           force_feasible=sum(v["force"] for v in cell)))
    return result


def surplus(fixture, pose, action):
    """Leveled straight-wall excess over S tolerance, before dynamic capture."""
    x, y, yaw = np.add(pose[:3], action)
    rot = Rotation.from_euler("z", [yaw], degrees=True).as_matrix()
    outer, post, _ = geometry(fixture, np.array([[x, y, 20.]]), rot)
    result = outer-tolerance(fixture.outer)
    return min(result, post-tolerance(fixture.inner)) if post is not None else result


def audit_iv(job, state, budgets, cells):
    """Independent membership check after all grid decisions have been frozen."""
    obs = observations(job, state, budgets)
    for (r,a,b),block in group(cells,"radius","angle","budget").items():
        iv = [row for row in block if row["phase"]=="IV"]
        if iv:
            image = camera(job, state["fork"], r, a)
            pieces = project(visual(obs[int(b==XJC)], image, r, a))
            for row in iv:
                row["iv_kept"] = contains(pieces, state["fork"])


def replay_failure(job, action, row, fixture):
    """Recover actuator trim and contact load for failed strict decisions only."""
    j,i,h = job
    with (LOCAL/(name(job)+".pkl")).open("rb") as f:
        sim = pickle.load(f)
    noise = long_noise(i) if h else disturbance(j,i)
    follow(sim, np.array(action), noise, "slow", True)
    if digest(trace(sim)) != row["trajectory_sha256"]:
        raise ValueError("failed-action replay differed")
    trim = 1000*sim.drives[sim.selected].trim[:2]
    end = int(row["release_step"] or row["steps"])
    start = int(row["fork"])+1400
    moving = list(sim.history)[start:end+1]
    window = list(sim.history)[end-299:]
    xyz = np.array([x[2:5] for x in window])
    rot = Rotation.from_quat([[*x[6:9], x[5]] for x in window]).as_matrix()
    row.update(trim_x_mm=trim[0], trim_y_mm=trim[1],
               pre_outer_mm=geometry(fixture, xyz[:300], rot[:300])[0],
               post_outer_mm=geometry(fixture, xyz[300:], rot[300:])[0],
               descent_lateral_peak_N=max(np.hypot(*x[10:12]) for x in moving))


def attach(job, state, budgets, grid, motions):
    obs = observations(job, state, budgets)[0]
    index = {(r["radius"],r["angle"],r["method"],r["budget"]):r for r in grid}
    for label, (radius, angle, groups) in REGIMES.items():
        if job[0] not in groups:
            continue
        image = camera(job, state["fork"], radius, angle)
        sensed = visual(obs, image, radius, angle)
        parts = project(sensed)
        # Two constructive same-yaw points under the tighter single-point
        # radius are also admitted by the multi-point model.
        excess = conflict(sensed)
        for row in motions:
            if row["regime"] != label:
                continue
            r = dict(row)
            if tuple(r["camera_"+k] for k in ("x","y","yaw")) != image:
                raise ValueError("camera mismatch")
            if r["prefix"] != state["info"]["prefix"] or r["case"] != name(job):
                raise ValueError("different fork")
            r.update(radius=radius, angle=angle, budget=CAL,
                     frame_contains_truth=contains(parts, state["fork"]),
                     initial_check=contains(parts, state["initial"]))
            issued = r["decision"]=="execute"
            r["execution"] = "strict" if issued else "degraded_fallback"
            for k in ENDPOINTS:
                r["strict_"+k] = issued and r[k]
                r["fallback_only_"+k] = None if issued else r[k]
            m = r["method"]
            if m in FUSION:
                r["witness_excess_mm"] = excess
                action = (r["dx"], r["dy"], r["turn"])
                if issued and not all(r[k] for k in ENDPOINTS):
                    replay_failure(job, action, r, obs.fixture)
                r.update(fork_surplus_mm=surplus(obs.fixture, state["fork"], action),
                         reference_surplus_mm=surplus(obs.fixture, state["initial"], action))
                cal = index[radius,angle,m,CAL]
                if (r["phase"],r["vision_ok"],r["force_ok"]) != (
                        cal["phase"],cal["vision"],cal["force"]):
                    raise ValueError(f"grid/LP disagreement {name(job)} {label} {m}")
                alt = index[radius,angle,m,XJC]
                r.update(xjc_phase=alt["phase"], xjc_cause=alt["cause"])
            yield r


def assemble():
    states, budgets = [read(LOCAL/(p+".json")) for p in ("states","budgets")]
    grid, rows = [], []
    for job in jobs():
        case = name(job)
        cells, motions = [read(LOCAL/p/(case+".json")) for p in ("grid","closed")]
        audit_iv(job, states[case], budgets, cells)
        grid.extend(cells)
        rows.extend(attach(job, states[case], budgets, cells, motions))
    validate(rows)
    write_csv(OUT/"phase_grid.csv", phases(grid))
    write_csv(OUT/"closed_loop_summary.csv", rows)


def validate(rows):
    cells = group(rows, "case","regime")
    if len(cells) != 288 or len(rows) != 2304:
        raise ValueError("incomplete R1/R2/R3")
    for job in jobs():
        for label, (radius, angle, groups) in REGIMES.items():
            if job[0] not in groups:
                continue
            cell = cells[name(job),label]
            if {r["method"] for r in cell} != set(CONTROLS+FUSION) or len(cell)!=8:
                raise ValueError("method set")
            if len(group(cell,"prefix","sample","fork","camera_x","camera_y","camera_yaw")) != 1:
                raise ValueError("unpaired")
            for r in cell:
                if (r["group"] != GROUPS[job[0]] or r["budget"] != CAL
                        or (r["radius"], r["angle"]) != (radius,angle)
                        or r["sample"] != r["fork"]-2 or r["ms"]<=0
                        or np.hypot(r["dx"],r["dy"]) > 8.000001 or abs(r["turn"])>10.
                        or (r["peak_force_N"]>12. or r["peak_moment_Nm"]>.5) != (r["stop"]=="load")):
                    raise ValueError("protocol or protection")
                allowed = r["decision"]=="execute"
                if r["method"] in FUSION:
                    if (allowed and r["witness_excess_mm"] is not None and
                            r["witness_excess_mm"] > 2*r["cap_mm"]+1e-6):
                        raise ValueError("contradicted by an admissible pair")
                    if (r["phase"] != classify(r["vision_ok"], r["force_ok"], allowed)
                            or allowed != (r["gate_reason"] == "ok")
                            or (allowed and (not r["yaw_ok"] or r["margin_mm"] < -1e-8))
                            or r["xjc_phase"] not in PHASES
                            or not allowed and r["decision"]!="abstain_phase_V"):
                        raise ValueError("gate mismatch")
                elif not allowed:
                    raise ValueError("control abstention")
                if r["execution"] != ("strict" if allowed else "degraded_fallback"):
                    raise ValueError("hidden fallback")
                for k, value in endpoints(r).items():
                    if (value != r[k] or r["strict_"+k] != (allowed and value)
                            or r["fallback_only_"+k] != (None if allowed else value)):
                        raise ValueError("endpoint accounting")
    for cell in group(rows, "case").values():
        if len(group(cell,"prefix"))!=1:
            raise ValueError("different regime prefixes")
        for equal in group(cell,"dx","dy","turn").values():
            if len(group(equal,"trajectory_sha256", *ENDPOINTS)) != 1:
                raise ValueError("identical commands diverged")
