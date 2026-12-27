"""A2 causal controllers. The policy interface has no pose truth or body IDs."""
from dataclasses import dataclass

import numpy as np

from assembly_lab.geometry import rotation
from assembly_lab.v7_contact import CYCLE, DELAY, DT, WINDOW, step
from .a2_geometry import POST_H, RIM_H
from .compliant_sim import AdmittanceXY

METHODS = ("M1_vision_only", "M2_wrench_pure", "M3_wrench_vis_yaw", "M4_oracle_select")
DEADBAND_N = .25
FEEDS = {"regular": 1.35, "slow": 4.05}
STROKE_MM = 8.
YAW_DEG = 10.


class DeadbandXY(AdmittanceXY):
    def update(self, measured_xy):
        force = np.asarray(measured_xy, dtype=float)
        if force.shape == (2,) and np.linalg.norm(force) <= DEADBAND_N:
            force = np.zeros(2)
        return super().update(force)


@dataclass(frozen=True)
class Observation:
    sample: int
    height: float
    wrench: tuple


def arrived(sim, noise):
    """Last 10 ms block at 1 ms sampling, newest sample is 1 ms old."""
    last = len(sim.history)-1-DELAY
    if last < CYCLE-2:
        raise ValueError("incomplete observation block")
    block = []
    for k in range(last-CYCLE+2, last+1, 2):
        row = sim.history[k]
        measured = np.array((*row[10:13], *row[14:17])) + noise[k]
        block.append(Observation(k, row[4], tuple(measured)))
    return block


def probe(sim, noise):
    """Stop at the first sustained observable Fz or at the end of the probe path."""
    servo = sim.drives[sim.selected]
    signal = None
    for _ in range(int(np.ceil(servo.ends[-1]/(CYCLE*DT)))):
        if step(sim, CYCLE):
            return None, "probe_load"
        hits = [o for o in arrived(sim, noise) if o.wrench[2] > .35]
        if len(hits) >= 3:
            signal = Observation(hits[-1].sample, float(np.median([o.height for o in hits])),
                                 tuple(np.median([o.wrench for o in hits], axis=0)))
            break
    pos, orient, _, _ = servo.target(sim.data.time)
    servo.path = [(0., pos, orient, np.zeros(3), np.zeros(3), 1.)]
    servo.ends = np.array([1.])
    sim.solve()
    return signal, "probe_load" if step(sim, 5*CYCLE) else ""


def wrench_translation(fixture, signal):
    """A fixed length prior, using no camera input. Arm in mm about the part origin."""
    if signal is None:
        return np.zeros(2), "no_trigger"
    post = fixture.inner is not None and (fixture.outer is None or
                                          signal.height >= 20+(POST_H+RIM_H)/2)
    z = (POST_H if post else RIM_H) - signal.height
    fx, fy, fz, mx, my, _ = signal.wrench
    if fz <= .35 or not np.isfinite([z, *signal.wrench]).all():
        return np.zeros(2), "weak"
    arm = (1000*np.array([-my, mx]) + z*np.array([fx, fy])) / fz
    length = np.linalg.norm(arm)
    if length < 1.:
        return np.zeros(2), "weak"
    # Contact gives a bearing, not a range. Use the midpoint of the planned
    # 1.5–6 mm radial range, without fitting on outcomes or true poses.
    return (3.75 if post else -3.75)*arm/length, "post" if post else "rim"


def vision_action(camera):
    xy = -np.asarray(camera[:2], dtype=float)
    return np.r_[xy / max(1., np.linalg.norm(xy)/STROKE_MM),
                 np.clip(-camera[2], -YAW_DEG, YAW_DEG)]


def decisions(fixture, signal, camera):
    force_xy, mode = wrench_translation(fixture, signal)
    vision = vision_action(camera)
    return (vision, np.r_[force_xy, 0.], np.r_[force_xy, vision[2]]), mode


def release_ready(block, earliest):
    last = block[-1]
    return (last.sample >= earliest and abs(last.height-20) < 1 and
            min(o.wrench[2] for o in block) > .1)


def follow(sim, action, noise, feed, compliant):
    """Native quintic raise, level, descend. Only the descent duration varies."""
    i = sim.selected
    servo = sim.drives[i]
    start = sim.data.time
    fork = len(sim.history)-1
    pos, orient, _, _ = servo.target(start)
    raised = np.r_[pos[:2], .065]
    delta = np.r_[action[:2]*.001, 0.]
    # Relative command about the programmed heading. No camera for M2.
    level = rotation([0., 0., orient.as_euler("xyz", degrees=True)[2]+action[2]])
    turn = (level*orient.inv()).as_rotvec()
    duration = FEEDS[feed]
    zero = np.zeros(3)
    servo.path = [(start, pos, orient, raised-pos, zero, .4),
                  (start+.4, raised, orient, delta, turn, .3),
                  (start+.7, raised+delta, level, np.array([0., 0., -.04525]), zero, duration)]
    servo.ends = start + np.array([.4, .7, .7+duration])
    sim.solve()
    control = DeadbandXY() if compliant else None
    held = 0
    cycles = round((.7+duration)/(CYCLE*DT))
    for tick in range(1, cycles+46):
        if step(sim, CYCLE):
            return "load"
        block = arrived(sim, noise)
        if control is not None and tick > 70:
            servo.trim[:2] = control.update(block[-1].wrench[:2])
            sim.solve()
        held = held+1 if release_ready(block, fork + cycles*CYCLE) else 0
        if held == 16:
            sim.design.parts[i].release_s = sim.data.time
            sim.solve()
            return step(sim, WINDOW)
    return "timeout"
