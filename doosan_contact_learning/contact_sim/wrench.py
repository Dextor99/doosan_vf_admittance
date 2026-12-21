"""Environment-on-peg loads in SI. All positions and unrotated vectors are in W."""
from dataclasses import dataclass
import mujoco as mj
import numpy as np

from .frames import _vec3


@dataclass(frozen=True)
class Wrench:
    force: np.ndarray
    moment: np.ndarray

    def __post_init__(self):
        for name in ("force", "moment"):
            vector = _vec3(getattr(self, name)).copy()
            vector.flags.writeable = False
            object.__setattr__(self, name, vector)

    def shift(self, old, new):
        return Wrench(self.force, self.moment + np.cross(_vec3(old)-_vec3(new), self.force))

    def task(self, frame):
        return Wrench(frame.vector_to_task(self.force), frame.vector_to_task(self.moment))


def resultant(loads, reference):
    """Sum (application position, local wrench in world axes) about reference."""
    origin = _vec3(reference)
    force, moment = np.zeros(3), np.zeros(3)
    for position, load in loads:
        force += load.force
        moment += load.moment + np.cross(_vec3(position)-origin, load.force)
    return Wrench(force, moment)


@dataclass(frozen=True)
class Contact:
    index: int
    geom0: int
    geom1: int
    position: np.ndarray
    load: Wrench


def peg_contacts(model, data):
    peg = model.geom("peg").id
    for i, c in enumerate(data.contact):
        a, b = map(int, c.geom)
        if peg not in (a, b):
            continue
        other = model.geom(b if a == peg else a)
        if not other.name.startswith("wall_"):
            continue
        raw = np.zeros(6)
        mj.mj_contactForce(model, data, i, raw)
        # Rows of frame are contact basis vectors in W. Wrench acts on geom1.
        rotation = c.frame.reshape(3, 3).T
        if peg == a:
            raw *= -1
        yield Contact(i, a, b, c.pos.copy(), Wrench(rotation @ raw[:3], rotation @ raw[3:]))


def peg_loads(model, data):
    """Use the solved geom pose, paired with the forces even after an Euler step."""
    geom = data.geom("peg")
    half = model.geom("peg").size[1] * geom.xmat.reshape(3, 3)[:, 2]
    wrist, tip = geom.xpos + half, geom.xpos - half
    points = list(peg_contacts(model, data))
    at_s = resultant(((p.position, p.load) for p in points), wrist)
    return points, wrist, tip, at_s, at_s.shift(wrist, tip)
