"""Fixed XY admittance in the insertion task frame, using SI units."""

from dataclasses import dataclass
from math import isfinite

import numpy as np

from .frames import _vec3


def _axis_values(values, name, *, allow_zero=False):
    array = np.asarray(values)
    if array.shape != (2,) or array.dtype.kind not in "iuf" or not np.isfinite(array).all():
        raise ValueError(f"{name} must contain two finite real values in task X, Y order")
    if np.any(array < 0 if allow_zero else array <= 0):
        raise ValueError(f"{name} must be {'nonnegative' if allow_zero else 'positive'}")
    return tuple(map(float, array))


@dataclass(frozen=True)
class AdmittanceConfig:
    period_s: float
    mass_kg: tuple[float, float]
    damping_ns_m: tuple[float, float]
    stiffness_n_m: tuple[float, float]
    max_speed_m_s: tuple[float, float]
    max_offset_m: tuple[float, float]

    def __post_init__(self):
        if type(self.period_s) not in (int, float) or not isfinite(self.period_s) or self.period_s <= 0:
            raise ValueError("period_s must be positive and finite")
        for name in ("mass_kg", "damping_ns_m", "stiffness_n_m", "max_speed_m_s", "max_offset_m"):
            values = _axis_values(getattr(self, name), name, allow_zero=(name == "stiffness_n_m"))
            object.__setattr__(self, name, values)
        # Schur stability of the unsaturated semi-implicit update.
        # For K=0 the position has a neutral mode and the same bound stabilizes velocity.
        for mass, damping, stiffness in zip(self.mass_kg, self.damping_ns_m, self.stiffness_n_m):
            dt = self.period_s
            if dt * (2 * damping + dt * stiffness) / mass >= 4:
                raise ValueError("period_s and gains violate the semi-implicit Euler stability bound")


@dataclass(frozen=True)
class AdmittanceState:
    offset_task_m: tuple[float, float, float] = (0.0, 0.0, 0.0)
    velocity_task_m_s: tuple[float, float, float] = (0.0, 0.0, 0.0)
    speed_limited_xy: tuple[bool, bool] = (False, False)
    offset_limited_xy: tuple[bool, bool] = (False, False)


class LateralAdmittance:
    """Compute an offset to add to the nominal task-frame position each period."""

    def __init__(self, config: AdmittanceConfig):
        self._config = config
        self.reset()

    @property
    def config(self):
        return self._config

    @property
    def state(self):
        return self._state

    def reset(self):
        self._state = AdmittanceState()

    def restore(self, state: AdmittanceState):
        self._state = state

    def step(self, force_task_n, reference_force_task_n=(0.0, 0.0, 0.0)):
        """Advance one control period with environment-on-tool force."""
        observed = _vec3(force_task_n)
        reference = _vec3(reference_force_task_n)
        cfg = self.config
        offsets = []
        velocities = []
        speed_hits = []
        offset_hits = []
        for i in range(2):
            x = self.state.offset_task_m[i]
            v = self.state.velocity_task_m_s[i]
            force_error = float(observed[i]) - float(reference[i])
            acc = (force_error - cfg.damping_ns_m[i] * v - cfg.stiffness_n_m[i] * x) / cfg.mass_kg[i]
            trial_v = v + cfg.period_s * acc
            if not isfinite(trial_v):
                raise ValueError("Nonfinite admittance velocity")
            v_cap = cfg.max_speed_m_s[i]
            v = min(max(trial_v, -v_cap), v_cap)
            trial_x = x + cfg.period_s * v
            if not isfinite(trial_x):
                raise ValueError("Nonfinite admittance offset")
            x_cap = cfg.max_offset_m[i]
            at_outward_limit = (trial_x >= x_cap and v > 0) or (trial_x <= -x_cap and v < 0)
            offsets.append(min(max(trial_x, -x_cap), x_cap))
            velocities.append(0.0 if at_outward_limit else v)
            speed_hits.append(abs(trial_v) > v_cap)
            offset_hits.append(at_outward_limit)
        self._state = AdmittanceState((*offsets, 0.0), (*velocities, 0.0),
                                     tuple(speed_hits), tuple(offset_hits))
        return self.state
