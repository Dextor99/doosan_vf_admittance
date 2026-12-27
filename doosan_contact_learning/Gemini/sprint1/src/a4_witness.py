"""Offline necessary-condition witnesses, independent of the policy's outer hull.

At one common yaw, take any two admissible translations. Their separation
along an opposing wall pair survives every common action. If the width needed
by those two translations exceeds even the largest width available across
all tested turns plus twice the capture radius, the two cannot both fit.
"""
import numpy as np

from .a2_geometry import solids, tolerance, walls
from .a3_theorem import boundary_distance
from .a4_baselines import inversion
from .continuous_fusion import PHI, rotation, unit


def conflict(obs):
    if obs.fixture.inner is not None:
        return None
    xy, rho = inversion(obs, "rim")
    if xy is None:
        return None
    f = obs.fixture
    n, b = walls(f)
    vertices = solids(f)[0][::2, :2]
    # Both profiles have opposing parallel faces along each coordinate axis.
    width = np.array([b[n[:, i] > .99999][0]+b[n[:, i] < -.99999][0] for i in range(2)])
    width -= 2*tolerance(f.outer)
    directions = unit(32)
    disk = np.vstack([np.zeros(2), *[directions*r for r in (.25, .5, .75, 1.)]])
    camera = np.array(obs.camera)
    translations = camera[:2]+obs.radius*disk
    translations = translations[np.linalg.norm(translations, axis=1) <= 6.]
    best = -np.inf
    for yaw in np.linspace(max(-6., camera[2]-obs.yaw_error), min(6., camera[2]+obs.yaw_error), 13):
        # Keep actual points inside both the measured ball and the unpadded CAD.
        rot = rotation(yaw)
        poly = vertices@rot
        candidates = np.vstack([xy+rho*disk, poly])
        q = candidates[((candidates@(n@rot).T <= (vertices@n.T).max(axis=0)+1e-9).all(axis=1))
                       & (np.linalg.norm(candidates-xy, axis=1) <= rho+1e-9)]
        if not len(q):
            continue
        good = translations[(translations@n.T >= b-(q@n.T).max(axis=0)).any(axis=1)]
        if len(good) < 2:
            continue
        available = width-np.min([np.ptp(poly@rotation(p), axis=0) for p in PHI], axis=0)
        delta = np.ptp(good, axis=0)-available
        axis = delta.argmax()
        if delta[axis] > best:
            endpoints = good[[good[:, axis].argmin(), good[:, axis].argmax()]]
            for point in endpoints:
                if boundary_distance(f, xy, point, yaw) > rho+1e-7:
                    raise ValueError("invalid CAD witness")
            best = float(delta[axis])
    return best if np.isfinite(best) else None
