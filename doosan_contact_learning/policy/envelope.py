"""T25 conditional load bounds for a fixed candidate. No action authorisation."""
from dataclasses import dataclass
from itertools import product
from math import cos, hypot, isfinite, pi, sin
from typing import NamedTuple, Sequence

import numpy as np

from .load_model import BLOCKS, TIMES, predict, vector

_SIGNS = np.array(list(product((-1., 1.), repeat=3)))


@dataclass(frozen=True)
class Uncertainty:
    axis: Sequence[float]
    half_width_m: Sequence[float]
    fixed_rad: float
    scalable_rad: float


@dataclass(frozen=True)
class Prediction:
    mode: str
    ms: int
    nominal: np.ndarray        # Task-frame wrist Fx, Fy, Fz, Mx, My, Mz
    sensitivity: np.ndarray    # 6 x 3, per metre of position error
    force_radius_n: float
    moment_radius_nm: float


def peg_predictions(model, radii, modes, view, delta_m):
    """Use the matched model's T24 radii. The caller verifies archive and scope."""
    for mode in modes:
        for ms in TIMES:
            nominal = predict(model, mode, ms, view, delta_m)
            c = [vector(model["modes"][mode][block]["horizons"][str(ms)]["C"], (3, 3))
                 for block in BLOCKS]
            yield Prediction(mode, ms, nominal, np.vstack(c),
                             radii[mode]["force"]["radius"], radii[mode]["moment"]["radius"])


class Bounds(NamedTuple):
    """Signed resistance (-axis), signed torsion (+axis) and transverse norms."""
    resistance_min_n: float
    resistance_max_n: float
    lateral_max_n: float
    torsion_min_nm: float
    torsion_max_nm: float
    bending_max_nm: float

    def margins(self, limits):
        """Positive is inside. Never reduce force and moment to one SI value."""
        return dict(resistance_min_n=self.resistance_min_n - limits.resistance_min_n,
                    resistance_max_n=limits.resistance_max_n - self.resistance_max_n,
                    lateral_max_n=limits.lateral_max_n - self.lateral_max_n,
                    torsion_min_nm=self.torsion_min_nm - limits.torsion_min_nm,
                    torsion_max_nm=limits.torsion_max_nm - self.torsion_max_nm,
                    bending_max_nm=limits.bending_max_nm - self.bending_max_nm)


@dataclass(frozen=True)
class RowCheck:
    mode: str
    ms: int
    bounds: Bounds
    margins: dict

    @property
    def violations(self):
        return tuple(k for k, margin in self.margins.items() if margin < 0)


@dataclass(frozen=True)
class Check:
    scale: float
    half_angle_rad: float
    rows: tuple[RowCheck, ...]

    @property
    def first_failure(self):
        return next((r for r in self.rows if r.violations), None)

    @property
    def passed(self):
        return bool(self.rows) and self.first_failure is None


@dataclass(frozen=True)
class Assessment:
    status: str
    lower: float | None
    upper: float | None
    at_one: Check | None
    error: str = ""

    @property
    def action_release(self):
        # T24 is diagnostic only, even for a mathematically feasible candidate.
        return False


def _nonnegative(value):
    x = float(vector(value, ()))
    if x < 0:
        raise ValueError("negative angle, scale or search parameter")
    return x


def _project(vertices, axis, delta, radius):
    """Reduce eight vertices per row and block. Use angle addition near the poles."""
    axial = vertices @ axis
    transverse = np.hypot.reduce(np.cross(vertices, axis), axis=-1)
    if delta == 0:
        low = high = axial
        side = transverse
    else:
        length = np.hypot.reduce(vertices, axis=-1)
        # Angular distances to -axis, +axis and the transverse plane. Zero
        # vertices have zero projection in every direction, with no R divisor.
        c, s = (0., 1.) if delta == pi/2 else (cos(delta), sin(delta))
        low = np.where(np.arctan2(transverse, -axial) <= delta, -length,
                       axial*c - transverse*s)
        high = np.where(np.arctan2(transverse, axial) <= delta, length,
                        axial*c + transverse*s)
        side = np.where(np.arctan2(abs(axial), transverse) <= delta, length,
                        transverse*c + abs(axial)*s)
    return (low.min(axis=-1) - radius, high.max(axis=-1) + radius,
            side.max(axis=-1) + radius)


class Envelope:
    """Freeze the complete mode × horizon grid and the mapped box for one action."""

    def __init__(self, predictions, modes, uncertainty, limits):
        modes = tuple(modes)
        if (not modes or any(not isinstance(m, str) or not m.strip() for m in modes)
                or len(set(modes)) != len(modes)):
            raise ValueError("empty or duplicate modes")
        # Earliest time first, with mode name as deterministic tie breaker.
        self.keys = tuple(product(TIMES, sorted(modes)))
        rows = sorted(predictions, key=lambda r: (r.ms, r.mode))
        if (any(not isinstance(r.ms, (int, np.integer)) for r in rows)
                or tuple((r.ms, r.mode) for r in rows) != self.keys):
            raise ValueError("empty, incomplete or duplicate mode/time grid")

        axis = vector(uncertainty.axis, (3,))
        length = hypot(*axis)
        width = vector(uncertainty.half_width_m, (3,))
        if not length or not isfinite(length) or min(width) < 0:
            raise ValueError("invalid axis or box")
        self.axis = axis / length
        self.fixed = _nonnegative(uncertainty.fixed_rad)
        self.scalable = _nonnegative(uncertainty.scalable_rad)
        self.limits = Bounds(*vector(limits, (6,)).tolist())
        if (self.limits.resistance_min_n > self.limits.resistance_max_n
                or self.limits.torsion_min_nm > self.limits.torsion_max_nm
                or min(self.limits.lateral_max_n, self.limits.bending_max_nm) < 0):
            raise ValueError("inconsistent limits")

        n = len(rows)
        # Preserve the joint position box. Independent component intervals lose
        # correlations between the three coordinates of a mapped force or moment.
        self.nominal = vector([r.nominal for r in rows], (n, 6)).reshape(n, 2, 1, 3)
        c = vector([r.sensitivity for r in rows], (n, 6, 3)).reshape(n, 2, 3, 3)
        self.offsets = (_SIGNS * width) @ c.swapaxes(-1, -2)
        self.radii = vector([(r.force_radius_n, r.moment_radius_nm) for r in rows], (n, 2))
        if np.any(self.radii < 0) or not np.isfinite(self.offsets).all():
            raise ValueError("invalid residual radius or mapped box")

    def check(self, scale):
        """Evaluate every prediction, including those after the first violation."""
        scale = _nonnegative(scale)
        delta = min(pi, self.fixed + scale*self.scalable)
        with np.errstate(over="raise", invalid="raise"):
            vertices = self.nominal + scale*self.offsets
            low, high, side = _project(vertices, self.axis, delta, self.radii)
            # Positive resistance opposes advance. Negating swaps endpoints.
            values = np.column_stack((-high[:, 0], -low[:, 0], side[:, 0],
                                      low[:, 1], high[:, 1], side[:, 1]))
        rows = []
        for (ms, mode), values_i in zip(self.keys, values.tolist()):
            bounds = Bounds(*values_i)
            margins = bounds.margins(self.limits)
            if not all(map(isfinite, margins.values())):
                raise ValueError("nonfinite load or margin")
            rows.append(RowCheck(mode, ms, bounds, margins))
        return Check(scale, delta, tuple(rows))

    def tolerance(self, *, cap, precision):
        """Search only the nested uncertainty sets of this frozen candidate."""
        cap, precision = _nonnegative(cap), _nonnegative(precision)
        if not cap or not precision:
            raise ValueError("cap and precision must be positive")
        one = self.check(1.)
        if not self.check(0.).passed:
            return Assessment("nominal_failure", None, None, one)
        if self.check(cap).passed:
            return Assessment("capped", cap, None, one)
        lo, hi = 0., cap
        while hi-lo > precision:
            mid = lo + (hi-lo)/2
            if mid == lo or mid == hi:
                raise ValueError("precision below floating-point resolution")
            if self.check(mid).passed:
                lo = mid
            else:
                hi = mid
        return Assessment("finite", lo, hi, one)


def assess(predictions, modes, uncertainty, limits, *, cap, precision):
    """Return a feasible lower and infeasible upper bracket, or an explicit status."""
    try:
        with np.errstate(over="raise", invalid="raise"):
            envelope = Envelope(predictions, modes, uncertainty, limits)
            return envelope.tolerance(cap=cap, precision=precision)
    except (ValueError, TypeError, LookupError, ArithmeticError, AttributeError) as exc:
        return Assessment("invalid", None, None, None, str(exc))
