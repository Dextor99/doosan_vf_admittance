"""Synchronous semi-implicit rigid-body integration and per-step load recording."""
from collections import deque
import csv
from dataclasses import dataclass
import warnings

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

from contact_sim.wrench import Wrench
from .geometry import compile_design, rotation

HEADER = ("time_s", "part", "x_mm", "y_mm", "z_mm", "qw", "qx", "qy", "qz",
          "contacts", "Fx_N", "Fy_N", "Fz_N", "norm_N", "Mx_Nm", "My_Nm", "Mz_Nm")


def angles(rot):
    with warnings.catch_warnings():
        warnings.filterwarnings("ignore", message="Gimbal lock detected.*")
        return rot.as_euler("xyz", degrees=True)


@dataclass
class Point:
    other: int
    pos: np.ndarray
    load: Wrench
    normal: float
    depth: float


class Servo:
    """World translation and shortest-axis rotation tracked at the part origin."""
    def __init__(self, p, model, b):
        self.start = np.array(p.pos)*.001
        self.trim = np.zeros(3)
        pos, rot = self.start, rotation(p.angles)
        self.path, self.offsets, ends = [], [np.zeros(3)], []
        t = 0.
        for row in p.segments():
            dt = row[0]
            delta, turn = np.array(row[1:4])*.001, rotation(row[4:]).as_rotvec()
            self.path.append((t, pos, rot, delta, turn, dt))
            pos, rot = pos+delta, Rotation.from_rotvec(turn)*rot
            self.offsets.append(pos-self.start)
            t += dt
            ends.append(t)
        self.ends = np.array(ends)
        self.k, self.kr = p.stiffness*1000, p.angular_k
        self.d = 2*p.damping*np.sqrt(model.body_subtreemass[b]*self.k)
        # Approximate effective rotational inertia about the driven body origin.
        test = mj.MjData(model)
        mj.mj_forward(model, test)
        mass = np.empty((model.nv, model.nv))
        mj.mj_fullM(model, mass, test.qM)
        a = model.body_dofadr[b]+3
        inertia, axes = np.linalg.eigh(mass[a:a+3, a:a+3])
        self.dr = (axes * (2*p.damping*np.sqrt(inertia*self.kr))) @ axes.T

    def target(self, time):
        i = min(int(self.ends.searchsorted(time)), len(self.path)-1)
        begin, pos, rot, delta, turn, duration = self.path[i]
        u = min(1., max(0., (time-begin)/duration))
        s = u**3*(10+u*(6*u-15))
        ds = 30*u**2*(1-u)**2/duration
        orient = Rotation.from_rotvec(s*turn) * rot
        return pos+s*delta+self.trim, orient, ds*delta, ds*turn

    def command(self, t, q, v):
        pos, rot, vel, omega = self.target(t)
        now = Rotation.from_quat(np.roll(q[3:7], -1))
        force = self.k*(pos-q[:3]) + self.d*(vel-v[:3])
        torque = self.kr*(now.inv()*rot).as_rotvec() + self.dr @ (now.inv().apply(omega)-v[3:6])
        return force, torque


class Simulation:
    def __init__(self, design, selected=None):
        self.design = design
        self.model = m = compile_design(design)
        self.dt = m.opt.timestep
        self.gravcomp = m.body_gravcomp.copy()
        self.ids = [m.body(f"p{i}").id for i in range(len(design.parts))]
        self.index = {b: i for i, b in enumerate(self.ids)}
        self.selected = len(self.ids)-1 if selected is None else selected
        self.reset()

    def reset(self):
        m = self.model
        m.body_gravcomp[:] = self.gravcomp
        self.data = d = mj.MjData(m)
        self.released = set()
        self.drives = {}
        for i, (p, b) in enumerate(zip(self.design.parts, self.ids)):
            a = m.body_dofadr[b]
            if p.mode == "free":
                d.qvel[a:a+3] = np.array(p.velocity)*.001
                d.qvel[a+3:a+6] = rotation(p.angles).inv().apply(np.radians(p.spin))
                d.qfrc_applied[a:a+3] = p.force
            if p.mode in ("slide", "hinge"):
                d.qfrc_applied[a] = p.effort
            if p.mode == "drive":
                self.drives[i] = Servo(p, m, b)
        self.solve()
        self.select(self.selected)

    def select(self, index):
        if not -1 <= index < len(self.ids):
            raise ValueError("选中零件不存在")
        self.selected = index
        self.history = deque(maxlen=60000)
        self.peak = 0.
        self.record()

    def solve(self):
        m, d = self.model, self.data
        for i, b in enumerate(self.ids):
            p = self.design.parts[i]
            v, q = m.body_dofadr[b], m.jnt_qposadr[m.body_jntadr[b]] if m.body_jntadr[b] >= 0 else -1
            if i in self.drives and p.release_s and d.time+1e-12 >= p.release_s:
                if i not in self.released:
                    self.released.add(i)
                    d.qfrc_applied[v:v+6] = 0.
                    # Switch off gravity compensation for the whole rigid assembly.
                    m.body_gravcomp[b] = 0.
                    m.body_gravcomp[m.body_parentid == b] = 0.
            elif i in self.drives:
                f, tau = self.drives[i].command(d.time, d.qpos[q:q+7], d.qvel[v:v+6])
                d.qfrc_applied[v:v+3], d.qfrc_applied[v+3:v+6] = f, tau
            elif p.mode == "free" and any(p.torque):
                rot = Rotation.from_quat(np.roll(d.qpos[q+3:q+7], -1))
                d.qfrc_applied[v+3:v+6] = rot.inv().apply(p.torque)
        mj.mj_forward(m, d)
        if (not np.isfinite(d.qacc).all() or np.any(np.abs(d.qacc) > 1e9)
                or np.any(d.warning.number)):
            raise ArithmeticError("解算异常。请复位并减小步长、初始穿入或伺服刚度")

    def advance(self, steps=1, stop_force=None):
        """Keep poses, contacts and accelerations at the same instant, even when paused."""
        for _ in range(steps):
            if stop_force is not None and self.norm >= stop_force:
                return True
            # mj_forward was already evaluated for the exact state being displayed.
            mj.mj_Euler(self.model, self.data)
            self.solve()
            self.record()
        return stop_force is not None and self.norm >= stop_force

    def contacts(self, i):
        """Transform MuJoCo geom1 loads to signed per-point world loads in one batch."""
        m, d, b = self.model, self.data, self.ids[i]
        c = d.contact
        bodies = m.geom_bodyid[c.geom]
        ids = np.flatnonzero(((bodies[:, 0] == b) | (bodies[:, 1] == b)) & (c.efc_address >= 0))
        raw = np.empty((len(ids), 6))
        for j, row in zip(ids, raw):
            mj.mj_contactForce(m, d, j, row)
        # Rows of frame are the world basis of the contact. Forces act on geom1.
        on_second = bodies[ids, 1] == b
        other = np.where(on_second, bodies[ids, 0], bodies[ids, 1])
        world = raw.reshape(-1, 2, 3) @ c.frame[ids].reshape(-1, 3, 3)
        world[~on_second] *= -1
        return other, c.pos[ids], world, raw[:, 0], c.dist[ids]

    def points_on(self, index):
        if not self.data.ncon:
            return
        for b, pos, loads, normal, dist in zip(*self.contacts(index)):
            yield Point(self.index[b], pos, Wrench(*loads), normal, max(0., -dist*1000))

    @property
    def points(self):
        if self._points is None:
            self._points = list(self.points_on(self.selected)) if self.selected >= 0 else []
        return self._points

    def record(self):
        i, d = self.selected, self.data
        self._points = None
        self.origin = d.xpos[self.ids[i]].copy() if i >= 0 else np.zeros(3)
        count, by_body = 0, {}
        force, moment = np.zeros(3), np.zeros(3)
        if i >= 0 and d.ncon:
            other, pos, loads, normal, _ = self.contacts(i)
            count = len(other)
            if count:
                force = loads[:, 0].sum(axis=0)
                moment = (loads[:, 1] + np.cross(pos-self.origin, loads[:, 0])).sum(axis=0)
                for b in set(other):
                    mask = other == b
                    by_body[self.index[b]] = (*loads[mask, 0].sum(axis=0), normal[mask].sum())
        self.load = Wrench(force, moment)
        self.norm = float(np.linalg.norm(force))
        self.peak = max(self.peak, self.norm)
        if i >= 0:
            self.history.append((d.time, self.design.parts[i].name, *self.origin*1000,
                                 *d.xquat[self.ids[i]], count, *force,
                                 self.norm, *moment, by_body))

    def export(self, path):
        others = sorted({i for row in self.history for i in row[-1]})
        cols = [f"{i+1}_{self.design.parts[i].name}_{axis}_N"
                for i in others for axis in ("Fx", "Fy", "Fz", "normal_sum")]
        with open(path, "w", encoding="utf-8-sig", newline="") as f:
            writer = csv.writer(f)
            writer.writerow([*HEADER, *cols])
            for row in self.history:
                values = [x for i in others for x in row[-1].get(i, (0, 0, 0, 0))]
                writer.writerow([*row[:-1], *values])
