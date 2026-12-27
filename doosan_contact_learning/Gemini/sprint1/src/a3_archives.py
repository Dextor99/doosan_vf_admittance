"""Read immutable development traces. Restore individual frames, never integrate a trajectory."""
from dataclasses import dataclass
import csv
from hashlib import sha256
from pathlib import Path

import mujoco as mj
import numpy as np

from assembly_lab.design import ROOT
from assembly_lab.physics import Simulation
from assembly_lab.v7_height import scene
from assembly_lab.v7_joint import disturbance
from policy.v70_signature import classify
from .a2_geometry import FIXTURES, Fixture, design
from .analyze_a2 import read_summary
from .audit_a2 import first_hit
from .run_a2 import LOCAL, cohort, jobs, disturbance as a2_noise

D12 = ROOT/"docs/V70/work/signature"
OUT = Path(__file__).resolve().parents[1]/"results/A3"


@dataclass
class Frame:
    tick: int
    pose: np.ndarray
    measured: np.ndarray
    clean: np.ndarray
    arms: np.ndarray
    normals: np.ndarray
    forces: np.ndarray
    torques: np.ndarray
    friction: np.ndarray
    modes: tuple
    residual: np.ndarray


@dataclass
class Window:
    case: str
    group: str
    fixture: Fixture | None
    tau: int
    initial: np.ndarray
    frames: list
    digest: str
    legacy: str = ""
    legacy_err: float | None = None
    height: int = 30


def records(path):
    with path.open(encoding="utf-8-sig", newline="") as stream:
        return list(csv.DictReader(stream))


def snapshot(sim, raw, k, stop_at, measured, clean):
    """Recover pre-solver velocity from the backward Euler-position difference."""
    model, data = sim.model, sim.data
    q = raw[k-2:k+1, 1:8].copy()
    q[:, :3] /= 1000
    data.time = raw[k, 0]
    data.qpos[:] = q[2]
    prev = np.empty(6)
    mj.mj_differentiatePos(model, prev, sim.dt, q[0], q[1])
    mj.mj_differentiatePos(model, data.qvel, sim.dt, q[1], q[2])
    data.qacc_warmstart[:] = (data.qvel-prev)/sim.dt
    if k > stop_at:
        servo = sim.drives[sim.selected]
        pos, orient, _, _ = servo.target(raw[stop_at, 0])
        servo.path = [(0., pos, orient, np.zeros(3), np.zeros(3), 1.)]
        servo.ends = np.array([1.])
    sim.solve()  # Servo loads and mj_forward only. No mj_step / advance.
    other, pos, w, normal, _ = sim.contacts(sim.selected)
    active = normal > 0.
    arms = (pos[active]-data.xpos[sim.ids[sim.selected]])*1000
    forces, torques = w[active, 0], w[active, 1]
    contact = data.contact
    bodies = model.geom_bodyid[contact.geom]
    mask = ((bodies == sim.ids[sim.selected]).any(axis=1) & (contact.efc_address >= 0))
    axes = contact.frame[mask][active, :3]
    friction = forces - axes*(forces*axes).sum(axis=1)[:, None]
    modes = tuple("post" if sim.design.parts[sim.index[b]].shape == "cylinder"
                  else "floor" if sim.index[b] == 0 else "rim" for b in other[active])
    summed = np.r_[forces.sum(axis=0), (np.cross(arms*.001, forces)+torques).sum(axis=0)]
    error = np.abs(summed-clean)
    if error[:3].max() > 1e-7 or error[3:].max() > 1e-8:
        raise ValueError(f"snapshot mismatch at tick {k}: {error}")
    return Frame(int(k), raw[k, 1:8], measured, clean, arms, normal[active],
                 forces, torques, friction, modes, error)


def d12_windows(studies):
    source = {}
    for group in ("", "staged", "flat"):
        for row in records(D12.parent/"height"/group/"summary.csv"):
            if row["method"] == "B4-A" and (group or row["height"] != "20"):
                source[int(row["parent"]), int(row["height"])] = row
    ledger = records(D12/"windows.csv")
    with np.load(D12/"windows.npz", allow_pickle=False) as archive:
        data = {k: archive[k] for k in archive.files}
    if len(source) != 96 or len(ledger) != 96 or len(data["parent"]) != 96:
        raise ValueError("incomplete D12 source")
    for j, row in enumerate(ledger):
        i, h = int(data["parent"][j]), int(data["height"][j])
        if (i, h) != (int(row["parent"]), int(row["height"])):
            raise ValueError("wrong D12 window")
        w, p, ticks = (data[k][j] for k in ("samples", "poses", "ticks"))
        direction, ix, info = classify(w, p, h)
        if (info["status"] != row["status"] or int(row["frames"]) != len(ix)
                or ticks[ix[-1]]*.5 != float(row["sample_ms"])):
            raise ValueError("D12 selection changed")
        ref = source[i, h]
        # windows.npz stores z and quaternion only. Read x,y and adjacent poses
        # from the original hash-pinned B4-A trace, never from the initial offset.
        end = int(ticks[-1])+2
        with np.load(studies/ref["folder"]/"trial_001.npz", allow_pickle=False) as trial:
            raw = trial["raw"][:end+1]
            normals = np.c_[trial["rim_normal_N"][ticks], trial["post_normal_N"][ticks]]
        digest = sha256(raw.tobytes()).hexdigest()
        if digest != ref["prefix"]:
            raise ValueError(f"D12 digest mismatch {i} H{h}")
        clean = raw[ticks][:, [9, 10, 11, 13, 14, 15]]
        np.testing.assert_array_equal(clean+disturbance(2*i+1)[ticks], w)
        np.testing.assert_array_equal(normals, data["loads"][j])
        np.testing.assert_array_equal(raw[ticks, 3:8], p)
        np.testing.assert_array_equal(raw[0, 1:3], data["truth"][j])
        legacy_err = None
        if direction is not None:
            xy = data["truth"][j]
            legacy_err = float(np.degrees(np.arccos(np.clip(-xy@direction/np.linalg.norm(xy), -1, 1))))
            np.testing.assert_allclose(legacy_err, float(row["error_deg"]), atol=1e-9)
        sim = Simulation(scene(i, h, "H20 分段" if h == 20 else "原轨迹"))
        frames = [snapshot(sim, raw, ticks[a], end-100, w[a], clean[a]) for a in ix]
        for a, frame in zip(ix, frames):
            totals = [sum(n for mode, n in zip(frame.modes, frame.normals) if mode == m)
                      for m in ("rim", "post")]
            np.testing.assert_allclose(totals, normals[a], atol=1e-5, rtol=0)
        yield Window(f"D12-{i:02d}-H{h}", "D12_tilt" if i >= 16 else "D12_level",
                     None, 3, raw[0, 1:8], frames, digest, row["status"], legacy_err, h)


def a2_windows(prefixes=LOCAL):
    published = {(r["case"], r["contact_ms"]): r for r in read_summary()}
    for index, parent, tau in jobs():
        f = FIXTURES[index]
        name = f"{f.key}-{parent:02d}"
        ref = published[name, tau]
        case = f"{name}-{tau}ms"
        with np.load(prefixes/(case+".npz"), allow_pickle=False) as data:
            raw, noise = data["raw"], data["error"]
        digest = sha256(raw.tobytes()).hexdigest()
        if digest != ref["prefix_sha256"] or len(raw)-1 != ref["fork"]:
            raise ValueError(f"bad A2 prefix {case}")
        np.testing.assert_array_equal(noise, a2_noise(index, parent)[:len(raw)])
        measured = raw[:, 8:14]+noise
        signal = first_hit(raw[:, 3], measured)
        if (signal.sample if signal else None) != ref["sample"]:
            raise ValueError("A2 selection changed")
        frames = []
        if signal:
            end = len(raw)-1-100
            ticks = np.arange(end-20, end, 2)
            hits = ticks[measured[ticks, 2] > .35]
            sim = Simulation(design(f, cohort(index)[0][parent], tau))
            frames = [snapshot(sim, raw, k, end, measured[k], raw[k, 8:14]) for k in hits]
            np.testing.assert_array_equal(np.median([a.measured for a in frames], axis=0), signal.wrench)
            np.testing.assert_equal(signal.wrench[2], ref["probe_fz_N"])
        yield Window(case, f.name[:2], f, tau, raw[0, 1:8], frames, digest)
