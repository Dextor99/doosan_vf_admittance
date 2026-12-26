"""One pose gesture. Draw on an isolated copy, then commit once on release."""
from copy import copy

import numpy as np
from scipy.spatial.transform import Rotation

from .geometry import rotation
from .physics import angles


class PoseDrag:
    def __init__(self, sim, operation, depth, view, handle=None):
        self.operation = operation
        self.handle = handle
        self.right, self.up, self.forward, scale = view
        self.mm_per_pixel = 1000*depth/scale
        self.index = sim.selected
        part = sim.design.parts[self.index]
        self.start = np.asarray(part.pos, dtype=float)
        self.initial = rotation(part.angles)
        self.pos = self.start
        self.start_angles = self.angles = part.angles
        self.change = Rotation.identity()
        self.caption = ""
        self.moved = False

        # This also works for fixed bodies and joint anchors, without editing qpos
        # or invalidating the solver's kinematic caches and contact samples.
        self.data = copy(sim.data)
        bodies = [sim.ids[self.index]] + [
            sim.ids[i] for i, p in enumerate(sim.design.parts)
            if p.mode == "child" and p.parent == self.index]
        self.mask = np.isin(sim.model.geom_bodyid, bodies)
        self.offsets = sim.data.geom_xpos[self.mask] - self.start*.001
        self.frames = sim.data.geom_xmat[self.mask].reshape(-1, 3, 3)

    def update(self, dx, dy):
        shift = np.zeros(3)
        spin = np.zeros(3)
        if self.handle is not None:
            axis, tangent, factor = self.handle
            amount = (dx*tangent.x() + dy*tangent.y())*factor
            if self.operation == "move":
                shift = axis*amount
            else:
                spin = axis*amount
        elif self.operation == "move":
            # Keep the picked surface point under the cursor in the image plane.
            shift = (self.right*dx - self.up*dy)*self.mm_per_pixel
        elif self.operation == "horizontal":
            # The camera has no roll. Keep both axes in XY, even in front view.
            right = np.array([self.right[0], self.right[1], 0.])
            right /= np.linalg.norm(right)
            away = np.array([-right[1], right[0], 0.])
            shift = (right*dx - away*dy)*self.mm_per_pixel
        elif self.operation == "lift":
            shift[2] = -dy*self.mm_per_pixel
        elif self.operation == "roll":
            spin = -self.forward*dx*.45
        else:
            spin = (self.up*dx + self.right*dy)*.45

        self.pos = self.start + shift
        self.angles = self.start_angles
        self.change = Rotation.from_rotvec(np.radians(spin))
        if np.any(spin):
            self.angles = angles(self.change*self.initial)
            self.caption = f"旋转  {np.linalg.norm(spin):.2f}°"
        else:
            self.caption = f"平移  {np.linalg.norm(shift):.2f} mm"
        self.moved = np.linalg.norm(shift) > 1e-8 or self.change.magnitude() > 1e-9
        self.data.geom_xpos[self.mask] = self.change.apply(self.offsets) + self.pos*.001
        self.data.geom_xmat[self.mask] = (self.change.as_matrix() @ self.frames).reshape(-1, 9)
