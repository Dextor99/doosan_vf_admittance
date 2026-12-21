"""Right-handed task frames and peg measurements. All positions use metres."""
from dataclasses import dataclass
from math import hypot, isfinite
from types import MappingProxyType
from typing import Mapping, NamedTuple, Sequence

import numpy as np

from .geometry import PEG_HALF_LENGTH_M, PLATE_HALF_THICKNESS_M


SI_UNITS = MappingProxyType(dict(length="m", time="s", angle="rad", force="N", torque="N·m"))


def validate_units(units: Mapping[str, str]) -> None:
    """Check the complete unit declaration at a config or dataset boundary."""
    if not isinstance(units, Mapping):
        raise ValueError("Expected a mapping of physical quantities to SI units")
    for quantity, expected in SI_UNITS.items():
        if units.get(quantity) != expected:
            raise ValueError(f"Expected {quantity} in {expected}, got {units.get(quantity)!r}")
    extra = units.keys() - SI_UNITS.keys()
    if extra:
        raise ValueError(f"Unknown unit declarations: {extra}")


def _vec3(values: Sequence[float]) -> np.ndarray:
    v = np.asarray(values)
    if v.shape != (3,) or v.dtype.kind not in "iuf" or not np.isfinite(v).all():
        raise ValueError("Expected three finite real coordinates")
    return v.astype(float, copy=False)


def _direction(values: Sequence[float]) -> np.ndarray:
    v = _vec3(values)
    length = hypot(*v)
    if not length or not isfinite(length):
        raise ValueError("A direction must have a finite, nonzero length")
    return v / length


class ForceComponents(NamedTuple):
    resistance_n: float
    lateral_n: float


class TaskFrame:
    """Local frame with +Z along advance and +X near the supplied lateral hint.

    The columns of R are the task axes in world coordinates. Translation
    applies only to points. Rotating a moment keeps its reference point fixed.
    """

    def __init__(self, origin_world_m: Sequence[float], *,
                 advance_world: Sequence[float], x_hint_world: Sequence[float]):
        self._origin = _vec3(origin_world_m).copy()
        z = _direction(advance_world)
        y = np.cross(z, _direction(x_hint_world))
        sine = hypot(*y)
        if sine < 1e-8:
            raise ValueError("Advance and X hint are parallel or nearly parallel")
        y /= sine
        x = np.cross(y, z)
        self._rotation = np.column_stack((x, y, z))

    def point_to_task(self, point_world_m: Sequence[float]) -> np.ndarray:
        return self._rotation.T @ (_vec3(point_world_m) - self._origin)

    def point_to_world(self, point_task_m: Sequence[float]) -> np.ndarray:
        return self._origin + self._rotation @ _vec3(point_task_m)

    def vector_to_task(self, vector_world: Sequence[float]) -> np.ndarray:
        return self._rotation.T @ _vec3(vector_world)

    def vector_to_world(self, vector_task: Sequence[float]) -> np.ndarray:
        return self._rotation @ _vec3(vector_task)

    def force_components(self, force_world_n: Sequence[float]) -> ForceComponents:
        """Resolve environment-on-tool force. Positive resistance opposes advance."""
        fx, fy, fz = self.vector_to_task(force_world_n)
        return ForceComponents(-float(fz), hypot(fx, fy))


def insertion_frame(*, entry_z_m: float = PLATE_HALF_THICKNESS_M) -> TaskFrame:
    """Use the bore entrance as origin and world (+X, -Y, -Z) as task axes."""
    return TaskFrame((0, 0, entry_z_m), advance_world=(0, 0, -1), x_hint_world=(1, 0, 0))


@dataclass(frozen=True)
class InsertionMeasurement:
    tip_world_m: tuple[float, float, float]
    depth_m: float


def measure_insertion(
    center_world_m: Sequence[float],
    *,
    half_length_m: float = PEG_HALF_LENGTH_M,
    entry_z_m: float = PLATE_HALF_THICKNESS_M,
) -> InsertionMeasurement:
    """Measure the actual peg's lower face centre and signed axial depth in metres.

    Insertion runs along world -Z. Above the opening depth is negative.
    This projection alone says nothing about lateral fit or task success.
    """
    x, y, z = _vec3(center_world_m).tolist()
    if not all(map(isfinite, (half_length_m, entry_z_m))):
        raise ValueError("Peg position and dimensions must be finite")
    if half_length_m <= 0:
        raise ValueError("Peg half-length must be positive")

    # Subtract from the centre height at entry so that this pose gives exact zero.
    depth = (entry_z_m + half_length_m) - z
    # Keep the tip on the same plane at entry despite subtraction roundoff.
    tip = (x, y, entry_z_m if depth == 0.0 else z - half_length_m)
    return InsertionMeasurement(tip, depth)
