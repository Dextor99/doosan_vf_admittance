"""S1-A1 actuation on the native 6-DOF assembly plant. SI units internally."""
from copy import copy

import numpy as np

from assembly_lab.physics import Servo, Simulation
from assembly_lab.v7_contact import CYCLE, DELAY, DT


class AdmittanceXY:
    """Backward Euler with a zero-order hold between 10 ms feedback ticks."""

    def __init__(self, mass=1., damping=80., stiffness=0.):
        if not np.isfinite([mass, damping, stiffness]).all() or (
                mass <= 0 or damping < 0 or stiffness < 0):
            raise ValueError("invalid admittance")
        self.mass, self.damping, self.stiffness = mass, damping, stiffness
        self.velocity = np.zeros(2)
        self.offset = np.zeros(2)

    def update(self, measured_xy):
        force = np.asarray(measured_xy, dtype=float)
        if force.shape != (2,) or not np.isfinite(force).all():
            raise ValueError("expected an arrived two-axis force sample")
        t = CYCLE * DT
        self.velocity = (self.mass * self.velocity + t * (force - self.stiffness * self.offset)) / (
            self.mass + t * self.damping + t * t * self.stiffness)
        self.offset += t * self.velocity
        return self.offset.copy()


class AnisotropicServo(Servo):
    """Keep the original translational damping coefficient across the Kxy sweep."""

    def __init__(self, part, model, body, kxy=4., kz=4., kr=12.):
        if not np.isfinite([kxy, kz, kr]).all() or min(kxy, kz, kr) <= 0:
            raise ValueError("invalid servo gains")
        reference = copy(part)
        reference.angular_k = kr
        super().__init__(reference, model, body)
        self.k = 1000. * np.array([kxy, kxy, kz])


class CompliantSimulation(Simulation):
    """Install a new controller at the branch point, preserving the probe prefix."""

    def reset(self):
        self.admittance = None
        self.ticks = []
        super().reset()

    def engage(self, kxy, noise, *, kz=4., kr=12., admittance_xy=False):
        if self.dt != DT or self.model.nv != 6 or self.selected != 3:
            raise ValueError("expected the D fixture at 0.5 ms")
        servo = AnisotropicServo(self.design.parts[3], self.model, self.ids[3], kxy, kz, kr)
        servo.path, servo.ends = self.drives[3].path, self.drives[3].ends
        self.drives[3] = servo
        self.admittance = AdmittanceXY() if admittance_xy else None
        self.noise = noise
        # follow() raises for 400 ms, levels for 300 ms, then starts descent.
        self.next_tick = len(self.history) - 1 + round(.7 / DT) + CYCLE

    def solve(self):
        if self.admittance is not None and not self.design.parts[3].release_s:
            step = round(self.data.time / DT)
            if step == self.next_tick:
                sample = step - DELAY
                # At solve(k), history contains at most k-1. No pose, labels,
                # floor channel, trial parameters or future samples enter update().
                measured = self.history[sample][10:12] + self.noise[sample, :2]
                self.drives[3].trim[:2] = self.admittance.update(measured)
                self.ticks.append((step, sample))
                self.next_tick += CYCLE
        super().solve()
