"""S1-A2. Paired native rollouts from independent, stratified fixture cohorts."""
import argparse
from concurrent.futures import ProcessPoolExecutor
from copy import deepcopy
import csv
from functools import lru_cache
from hashlib import sha256
from pathlib import Path

import numpy as np
from scipy.signal import lfilter

from assembly_lab.design import ROOT
from assembly_lab.physics import Simulation
from experiments.v70_boundary import trace
from .a2_control import METHODS, decisions, follow, probe
from .a2_geometry import FIXTURES, design, score

OUT = Path(__file__).resolve().parents[1]/"results/A2"
LOCAL = ROOT/"outputs/gemini_sprint1/A2"
SEED = 270212
N = 32
PRIMARY = "main_3ms"
AUDITS = ("K4_3ms", "slow_3ms", "regular_1ms", "slow_1ms")
ENDPOINTS = ("physically_seated", "no_side_load_seated", "fixture_strict_ok")


@lru_cache(maxsize=10)
def cohort(index):
    """Independent Latin hypercube per fixture; no use of any rollout outcomes."""
    rng = np.random.default_rng([SEED, index])
    r, a, yaw, roll, pitch, e, b, eyaw = [
        lo+(hi-lo)*(rng.permutation(N)+rng.random(N))/N
        for lo, hi in ((1.5, 6.), (0., 2*np.pi), (-6., 6.), (-.5, .5), (-.5, .5),
                       (.5, 4.), (0., 2*np.pi), (-3., 3.))]
    pose = np.column_stack((r*np.cos(a), r*np.sin(a), yaw, roll, pitch))
    camera = pose[:, :3]+np.column_stack((e*np.cos(b), e*np.sin(b), eyaw))
    return pose, camera


def disturbance(index, parent):
    rng = np.random.default_rng([SEED, index, parent, 1])
    white = rng.normal(size=(20000, 6))
    ar = lfilter([np.sqrt(.19)], [1., -.9], white, axis=0)
    drift = np.linspace(0., 1., len(ar))[:, None] * rng.uniform(-.5, .5, 6)
    return (ar+drift)*[.08, .08, .08, .004, .004, .004]


def core(fixture):
    return fixture.name[:2] in ("G2", "G4") and fixture.outer in (.6, 1.2)


def jobs():
    for index, fixture in enumerate(FIXTURES):
        for parent in range(N):
            yield index, parent, 3
            if core(fixture):
                yield index, parent, 1


def arms(fixture, parent, tau):
    if tau == 1:
        return ("regular_1ms", "slow_1ms")
    subset = ("K4_3ms",) if parent % 4 == 0 else ()
    return (PRIMARY,) + subset + (("slow_3ms",) if core(fixture) else ())


def oracle(rows):
    """A real previously scored branch, never an action or a new rollout."""
    best = max(rows, key=lambda r: (r["fixture_strict_ok"], r["no_side_load_seated"],
                                    r["physically_seated"], -r["peak_force_N"]))
    return dict(best, method=METHODS[3], selected=best["method"])


def simulate(job, keep=False):
    index, parent, tau = job
    fixture = FIXTURES[index]
    poses, cameras = cohort(index)
    pose, camera = poses[parent], cameras[parent]
    noise = disturbance(index, parent)
    sim = Simulation(design(fixture, pose, tau))
    if sim.model.nv != 6 or sim.dt != .0005:
        raise ValueError("expected native 6-DOF assembly at 0.5 ms")
    obs, common = probe(sim, noise)
    prefix = trace(sim)
    digest = sha256(prefix.tobytes()).hexdigest()
    case = f"{fixture.key}-{parent:02d}"
    if keep:
        np.savez_compressed(LOCAL/f"{case}-{tau}ms.npz", raw=prefix,
                            error=noise[:len(prefix)], camera=camera)
    if common:
        actions, direction = (None,)*3, "blocked"
    else:
        actions, direction = decisions(fixture, obs, camera)
    # The following truth fields belong to the score ledger, never to decisions().
    meta = dict(fixture=fixture.name, key=fixture.key, case=case, parent=parent,
                contact_ms=tau, prefix_sha256=digest, fork=len(prefix)-1,
                sample=obs.sample if obs else None, probe_z_mm=obs.height if obs else None,
                probe_fz_N=obs.wrench[2] if obs else None, inferred_mode=direction, common=common,
                x_mm=pose[0], y_mm=pose[1], yaw_deg=pose[2], roll_deg=pose[3], pitch_deg=pose[4],
                camera_x_mm=camera[0], camera_y_mm=camera[1], camera_yaw_deg=camera[2])
    rows = []
    for arm in arms(fixture, parent, tau):
        feed = "slow" if arm.startswith("slow") else "regular"
        compliant = not arm.startswith("K4")
        paired = []
        for method, action in zip(METHODS[:3], actions):
            branch = sim if common else deepcopy(sim)
            stop = common or follow(branch, action, noise, feed, compliant)
            if sha256(trace(branch)[:len(prefix)].tobytes()).hexdigest() != digest:
                raise ValueError("nonidentical probe prefix")
            values = score(branch, fixture, stop)
            dx, dy, turn = action if action is not None else (None,)*3
            paired.append(dict(meta, arm=arm, feed=feed, method=method, selected="",
                               actuator="admittance_xy" if compliant else "K4",
                               dx_mm=dx, dy_mm=dy, turn_deg=turn,
                               trim_mm=1000*np.linalg.norm(branch.drives[branch.selected].trim[:2]),
                               **values))
        rows.extend([*paired, oracle(paired)])
    return rows


def main(workers, keep):
    OUT.mkdir(parents=True, exist_ok=True)
    if keep:
        LOCAL.mkdir(parents=True, exist_ok=True)
    todo = list(jobs())
    with ProcessPoolExecutor(workers) as pool, (OUT/"summary.csv").open(
            "w", encoding="utf-8", newline="") as out:
        for n, result in enumerate(pool.map(simulate, todo, [keep]*len(todo)), 1):
            if n == 1:
                writer = csv.DictWriter(out, fieldnames=result[0].keys(), lineterminator="\n")
                writer.writeheader()
            writer.writerows(result)
            if n % 8 == 0:
                out.flush()
                print(f"{n}/{len(todo)} shared probes", flush=True)
    from .analyze_a2 import analyze
    analyze()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--workers", type=int, default=6)
    parser.add_argument("--keep-prefixes", action="store_true")
    args = parser.parse_args()
    main(args.workers, args.keep_prefixes)
