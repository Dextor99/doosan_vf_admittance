"""Frozen blind cohort. One independent dynamics rollout per method and held-out pose."""
import argparse
from concurrent.futures import ProcessPoolExecutor
from hashlib import sha256
from pathlib import Path

import numpy as np
from scipy.signal import lfilter
from scipy.spatial.transform import Rotation

from assembly_lab.geometry import rotation
from assembly_lab.physics import Simulation
from assembly_lab.v7_contact import CYCLE, WINDOW, step
from .a2_geometry import Fixture, endpoints, tolerance
from .a5_protocol import save
from .a6_protocol import LOCAL as RAW, checksum, clone, insert, path, probe, reference
from .a6_run import ZERO, outcome
from .a6_set_carving import Vision
from .s1_final_geometry import G5, cad, specimen
from .s1_final_policy import Controller, METHODS

OUT = Path(__file__).resolve().parents[1]/"results/FINAL"
LOCAL = RAW.parent/"FINAL"
SPECS = {
    "U1_G5_easy": (1., 1.5, .5, .25),
    "U2_G5_mid": (1., 1.5, 2.6, .75),
    "U3_G5_tight": (.6, .5, 2., .5),
    "U4_mid_easy": (.8, 1., .4, .25),
    "U5_mid_funnel": (.8, 1., 2., .5),
    "U6_mid_hard": (.8, 1., 3.2, .5),
}


def jobs():
    for i, mode in enumerate(SPECS):
        for shape in ((G5,) if i < 3 else ("G2_d_outer_only", "G4_cut_rect")):
            for parent in range(32 if i < 3 else 16):
                yield mode, shape, parent


def key(job):
    mode, shape, parent = job
    return f"{mode}-{shape[:2]}-{parent:02d}"


def seed(job):
    mode, shape, _ = job
    return [270217 if shape == G5 else 270218, list(SPECS).index(mode)+1, int(shape[1])]


def initial_pose(job):
    rng = np.random.default_rng(seed(job))
    count = 32 if job[1] == G5 else 16
    r, a, yaw, roll, pitch = [
        (lo+(hi-lo)*(rng.permutation(count)+rng.random(count))/count)[job[2]]
        for lo, hi in ((1.5, 6.), (0., 2*np.pi), (-6., 6.), (-.5, .5), (-.5, .5))]
    return r*np.cos(a), r*np.sin(a), yaw, roll, pitch


def noise_stream(job):
    rng = np.random.default_rng([*seed(job), job[2], 1])
    white = rng.normal(size=(20000, 6))
    drift = rng.uniform(-.5, .5, 6)
    raw = np.vstack((white, rng.normal(size=(30000, 6))))
    ar = lfilter([np.sqrt(.19)], [1., -.9], raw, axis=0)
    t = np.r_[np.linspace(0., 1., 20000), np.arange(20000, 50000)/19999.]
    return (ar+t[:, None]*drift)*[.08, .08, .08, .004, .004, .004]


def setup(job):
    c, bevel, radius, half = SPECS[job[0]]
    f = Fixture(job[1], None, c)
    sim = Simulation(specimen(f, initial_pose(job), bevel))
    if sim.dt != .0005 or sim.model.nv != 6:
        raise ValueError("plant configuration")
    pos, orient = reference(sim)
    path(sim, pos, rotation([0., 0., orient.as_euler("xyz", degrees=True)[2]]), .3)
    if step(sim, 30*CYCLE):
        raise ValueError("leveling")
    row = sim.history[-1]
    yaw = Rotation.from_quat([*row[6:9], row[5]]).as_euler("xyz", degrees=True)[2]
    rng = np.random.default_rng([*seed(job), job[2], 2])
    angle = rng.uniform(0., 2*np.pi)
    xy = row[2:4]+radius*np.sqrt(rng.random())*np.array([np.cos(angle), np.sin(angle)])
    return sim, noise_stream(job), Vision(f, bevel, (*xy, yaw+rng.uniform(-half, half)), radius, half)


def score(sim, f, stop):
    if f.name != G5:
        return outcome(sim, f, stop)
    # A2 free-pose evaluator specialized to the actual G5 extrusion.
    release = round(sim.design.parts[-1].release_s/sim.dt)
    end = release or len(sim.history)-1
    window = list(sim.history)[max(0, end-WINDOW+1):]
    pre = window[:WINDOW]
    xyz = np.array([r[2:5] for r in window])
    rot = Rotation.from_quat([[*r[6:9], r[5]] for r in window]).as_matrix()
    p, normals, bounds = cad(f)
    verts = np.array([[x, y, z] for x, y in p for z in (-20., 20.)])
    world = verts@rot.transpose(0, 2, 1)+xyz[:, None, :]
    gaps = (bounds-world[:, :, :2]@normals.T).min(axis=(1, 2))
    slip = np.linalg.norm(xyz[WINDOW:]-xyz[WINDOW-1], axis=1).max() if release else None
    result = dict(stop=stop, release_step=release, steps=len(sim.history)-1, c_in_mm=None,
                  c_out_mm=f.outer, tol_out_mm=tolerance(f.outer), min_post_margin_mm=None,
                  min_outer_margin_mm=gaps.min(), pre_mm=gaps[:WINDOW].min() if release else None,
                  post_mm=gaps[WINDOW:].min() if release else None,
                  min_floor_N=min(r[-1].get(0, (0.,)*4)[2] for r in pre),
                  side_peak_N=max(sum(v[3] for i, v in r[-1].items() if i != 0) for r in pre),
                  slip_mm=slip, depth_error_mm=np.abs(world[:, ::2, 2]).max(),
                  peak_force_N=sim.peak, trajectory=checksum(sim), time_ms=(len(sim.history)-1)*.5,
                  peak_moment_Nm=np.linalg.norm([r[14:17] for r in sim.history], axis=1).max())
    result.update(endpoints(result))
    return result


def roll(sim, noise, v, method):
    policy = Controller(v, method)
    d = policy.start()
    prev, records, stop = ZERO, [], ""
    while d.status == "probe":
        if len(records) >= 4:
            raise ValueError("probe budget")
        obs = probe(sim, noise, prev, d.action, v.bevel)
        prev = d.action
        records.append([*prev, obs.sample, obs.fork, obs.count,
                        *([obs.signal.z, *obs.signal.wrench] if obs.signal else [])])
        stop = obs.stop
        if stop:
            break
        d = policy.observe(d, obs.signal)
    decision = "probe_stop" if stop else d.status
    stop = stop or insert(sim, noise, prev, d.action, decision in ("entered", "blind_bevel"))
    return dict(method=method, decision=decision, action=d.action, probes=records,
                route=policy.route, **score(sim, v.fixture, stop))


def run_case(job):
    root, noise, v = setup(job)
    branches = [roll(clone(root), noise, v, method) for method in METHODS]
    save(LOCAL/(key(job)+".json"), dict(prefix=checksum(root), camera=v.camera,
                                      noise=sha256(noise.tobytes()).hexdigest(), branches=branches))
    return key(job)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--workers", type=int, default=8)
    parser.add_argument("--resume", action="store_true")
    args = parser.parse_args()
    LOCAL.mkdir(exist_ok=True, parents=True)
    todo = [j for j in jobs() if not args.resume or not (LOCAL/(key(j)+".json")).exists()]
    with ProcessPoolExecutor(args.workers) as pool:
        for i, case in enumerate(pool.map(run_case, todo), 1):
            if i%8 == 0 or i == len(todo):
                print(i, len(todo), case, flush=True)
