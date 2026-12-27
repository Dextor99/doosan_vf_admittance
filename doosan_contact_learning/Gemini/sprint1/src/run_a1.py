"""S1-A1 only. Run from doosan_contact_learning with python -m Gemini.sprint1.src.run_a1."""
import argparse
import csv
from concurrent.futures import ProcessPoolExecutor
from copy import deepcopy
from dataclasses import dataclass, replace
from functools import partial
from hashlib import sha256
from itertools import product
from pathlib import Path

import numpy as np

from assembly_lab import v7_contact as base
from assembly_lab.design import ROOT
from assembly_lab.v7_height import scene, disturbance
from experiments.v70_boundary import sections, trace, slack
from experiments.v70_confusion import read
from .compliant_sim import CompliantSimulation
from .seating import score, side_loads

OUT = Path(__file__).resolve().parents[1] / "results/A1"
WORK = ROOT / "docs/V70/work"
GAPS = (1., .3, 0., -.3, -.6, -.9, -1.2, -1.5, -2., -2.5)
YAWS = (3., 4., 4.5, 5., 5.5, 6., 7.)
MIRROR = "admittance_xy_mirror"
MODES = {"K4": 4., "K1": 1., "K0.3": .3, "admittance_xy": 4.}
# height/flat's conservative straight bore (inscribed circle of the STL bore).
BORE = 25 * np.cos(np.pi/48) - 22


@dataclass(frozen=True)
class Trial:
    group: str
    case: str
    gap: float
    yaw: float
    az: int | None = None
    rim: int = 1
    post: int = 2
    mu: float = .18
    tau: int = 3
    parent: int = 18
    height: int = 30
    clearance: int = 3
    source: dict | None = None


def grid():
    poses = [Trial("translation", f"T{az}-{j:02}", g, 0., az)
             for az in (0, 45) for j, g in enumerate(GAPS, 1)]
    poses += [Trial("yaw", f"Y{y:g}", float(min(slack(y, 3))), y) for y in YAWS]
    for w, mu in product((0, 1, 2), (.05, .18, .30)):
        for tau in ((3, 1) if mu == .18 else (3,)):
            for pose in poses:
                yield replace(pose, rim=w, post=w, mu=mu, tau=tau)
    for pose, (rim, post) in product(poses, ((2, 0), (0, 2))):
        yield replace(pose, rim=rim, post=post)


def historical():
    seen = set()
    for r in read(WORK / "height/flat/summary.csv"):
        key = (r["parent"], r["height"], r["goal"])
        if r["reason"] == "rim" and key not in seen:
            seen.add(key)
            parent, h = int(r["parent"]), int(r["height"])
            heading = scene(parent, h).parts[3].angles[2] + float(r["turn"])
            yield Trial("flat", "F" + "-".join(key), float(r["target_gap"]), heading,
                        parent=parent, height=h, source=r)
    # Keep the 1 and 2 mm cohorts distinct. IDs count data rows from 1.
    for i, r in enumerate(read(WORK / "signature/pressure.csv"), 1):
        if r["result"] == "timeout" and r["bevel"] in ("1", "2"):
            trial = Trial("D12", f"D{i:03}", float(r["static"]), float(r["angle"]),
                          int(r["az"]), int(r["bevel"]), clearance=int(r["gap"]), source=r)
            yield trial
            if trial.rim == 1:
                yield replace(trial, group="gate_off")


def direction(az):
    return np.array([np.cos(np.radians(az)), np.sin(np.radians(az))])


def setup(t):
    """Prepare exogenous test conditions and fixed commands before simulation."""
    d = scene(t.parent, t.height, "H20 分段" if t.height == 20 else "原轨迹")
    d.contact_ms = t.tau
    for p in d.parts:
        p.friction = t.mu
    _, rim, post, part = d.parts
    rim.size = (110, 130, t.clearance, 20, t.rim)
    post.size = (44, t.height, t.post)
    if t.source is None:
        xy = direction(t.az) * (BORE - t.gap) if t.group == "translation" else np.zeros(2)
        part.pos = (*map(float, xy), 65.)
        part.angles = (0., 0., t.yaw)
        # Same zero correction in every grid cell. No initial error estimator.
        return d, np.zeros(2), 0.
    if t.group == "flat":
        return d, np.array([float(t.source[k]) for k in ("dx", "dy")]), float(t.source["turn"])
    # D12 specified absolute fixture setpoints. Express that archived open-loop
    # schedule relative to the programmed drive start (no simulation state).
    xy = t.clearance * float(t.source["fraction"]) * direction(t.az)
    return d, xy - part.pos[:2], t.yaw - part.angles[2]


def check_baseline(t, raw, result):
    r = t.source
    if t.group == "D12":
        if sha256(raw.tobytes()).hexdigest() != r["sha256"]:
            raise ValueError(f"{t.case} changed D12 trajectory")
    elif t.group == "flat":
        np.testing.assert_allclose(
            [result[k] for k in ("release_step", "peak_force_N", "final_z_mm",
                                 "mesh_outer_mm", "mesh_post_mm")],
            [float(r[k]) for k in ("release_index", "peak_n", "final_z_mm", "wall", "hole")],
            rtol=0, atol=1e-8)
    if t.group in ("flat", "D12") and result["reason"] != r.get("reason", r.get("result")):
        raise ValueError(f"{t.case} changed baseline outcome")


def mirror_cases():
    # Diagnostic only. Keep the probe and Fz unchanged, reverse the whole
    # lateral sensor error process (correlated noise and drift) after branching.
    for t in [*historical(), *grid()]:
        if t.group != "gate_off" and t.mu == .18 and t.tau == 3 and (
                t.source or t.rim == t.post):
            yield t


def run_pair(t, *, mirror=False):
    design, delta, turn = setup(t)
    parent = CompliantSimulation(design, 3)
    noise = disturbance(2*t.parent+1)
    if t.source and base.probe(parent, noise):
        raise ValueError(f"{t.case} historical prefix mismatch")
    prefix = trace(parent)
    parts = sections(design)
    descent = [(r[0], r[3]) for r in design.parts[3].trajectory]
    lateral = t.group == "D12"
    if lateral and t.mu != .18:
        raise ValueError("historical lateral gate is fixed at 0.18")
    rows = []
    if mirror:
        noise[len(prefix):, :2] *= -1
    modes = {MIRROR: MODES["admittance_xy"]} if mirror else MODES
    for mode, kxy in modes.items():
        sim = deepcopy(parent)
        sim.engage(kxy, noise, admittance_xy=mode in ("admittance_xy", MIRROR))
        stop = base.follow(sim, delta, -turn, 2, noise, descent, align_flat=True, lateral=lateral)
        raw = trace(sim)
        np.testing.assert_array_equal(prefix, raw[:len(prefix)])
        release = round(sim.design.parts[3].release_s / base.DT)
        result = score(raw, release, t.height, t.clearance, parts, t.post)
        if stop and stop != result["reason"]:
            raise ValueError("interlock disagrees with trajectory")
        if mode == "K4" and t.source:
            check_baseline(t, raw, result)
        if sim.admittance is not None:
            expected = range(len(prefix)-1+1420, (release or len(raw)-1)+1, base.CYCLE)
            if sim.ticks != [(i, i-base.DELAY) for i in expected]:
                raise ValueError("unexpected feedback timing")
        rows.append(dict(group=t.group, case=t.case, target_gap_mm=t.gap, az_deg=t.az,
                         yaw_deg=t.yaw, rim_mm=t.rim, post_mm=t.post, mu=t.mu,
                         contact_ms=t.tau, mode=mode, Kxy_N_mm=kxy, height_mm=t.height,
                         clearance_mm=t.clearance, lateral_gate=lateral, seed=76001+2*t.parent,
                         fork=len(prefix)-1, updates=len(sim.ticks), **result,
                         **side_loads(sim.history, release, len(prefix)-1),
                         trim_mm=1000*np.linalg.norm(sim.drives[3].trim[:2])))
    return rows


def simulate(workers, mirror):
    jobs = list(mirror_cases()) if mirror else [*historical(), *grid()]
    fn = partial(run_pair, mirror=mirror)
    with ProcessPoolExecutor(workers) as pool, (OUT / "summary.csv").open(
            "a" if mirror else "w", encoding="utf-8", newline="") as f:
        for j, rows in enumerate(pool.map(fn, jobs), 1):
            if j == 1:
                writer = csv.DictWriter(f, fieldnames=list(rows[0]), lineterminator="\n")
                if not mirror:
                    writer.writeheader()
            writer.writerows(rows)
            if j % 20 == 0 or j == len(jobs):
                f.flush()
                print(f"{j}/{len(jobs)} {'mirror checks' if mirror else 'matched sets'}", flush=True)


def main(workers):
    OUT.mkdir(exist_ok=True, parents=True)
    simulate(workers, mirror=False)
    simulate(workers, mirror=True)
    from .analyze_a1 import analyze
    analyze()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--workers", type=int, default=6)
    main(parser.parse_args().workers)
