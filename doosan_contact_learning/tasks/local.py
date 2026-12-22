"""Local geometry. Rotation probes are independent of the translation-only V1 menu."""
from math import cos, hypot, isfinite, pi, remainder, sin

import numpy as np

from contact_sim.frames import TaskFrame, _direction, _vec3
from contact_sim.wrench import Wrench


def axes(frame):
    """Columns are local unit axes expressed in world coordinates."""
    return np.column_stack([frame.vector_to_world(e) for e in np.eye(3)])


def surface_frame(origin_m, tangent, inward, *, nominal_inward, previous=None,
                  max_turn_rad=pi/6):
    """+X follows the projected path, +Z points into the surface."""
    if not isfinite(max_turn_rad) or not 0 < max_turn_rad < pi:
        raise ValueError("invalid turn limit")
    normal = _direction(inward)
    if normal @ _direction(nominal_inward) <= 0:
        raise ValueError("normal flip")
    frame = TaskFrame(origin_m, advance_world=normal, x_hint_world=tangent)
    if previous is not None:
        relative = axes(previous).T @ axes(frame)
        if (np.trace(relative)-1)/2 < cos(max_turn_rad)-1e-12:
            raise ValueError("adjacent frame jump")
    return frame


def slot_frame(origin_m, insertion, key_axis):
    return TaskFrame(origin_m, advance_world=insertion, x_hint_world=key_axis)


def yaw_error_rad(actual, target, symmetry_order=1):
    """Smallest signed residual about slot +Z. A keyed D part has order one."""
    if type(symmetry_order) is not int or symmetry_order < 1 or not all(
            isfinite(x) for x in (actual, target)):
        raise ValueError("invalid yaw or symmetry")
    return remainder(actual-target, 2*pi/symmetry_order)


def six(values):
    a = np.asarray(values)
    if a.shape != (6,) or a.dtype.kind not in "iuf" or not np.isfinite(a).all():
        raise ValueError("expected six finite components")
    return a.astype(float)


def validate_v1(task, values):
    delta = six(values)
    if (task.dof_mask != (1, 1, 1, 0, 0, 0)
            or any(type(x) is not int for x in task.dof_mask)
            or type(task.scale_m) not in (int, float) or not isfinite(task.scale_m)
            or task.scale_m <= 0 or type(task.scale_rad) not in (int, float)
            or task.scale_rad != 0 or np.any(delta[3:])):
        raise ValueError("V1 requires positive translation scale and masked zero rotation")
    return delta


def normalize(task, delta):
    a = validate_v1(task, delta)
    a[:3] /= task.scale_m
    return tuple(six(a))


def restore(task, normalized):
    a = validate_v1(task, normalized)
    a[:3] *= task.scale_m
    return tuple(six(a))


def to_world(frame, delta):
    a = six(delta)
    return np.r_[frame.vector_to_world(a[:3]), frame.vector_to_world(a[3:])]


def to_local(frame, delta):
    a = six(delta)
    return np.r_[frame.vector_to_task(a[:3]), frame.vector_to_task(a[3:])]


def apply_probe(frame, center_world_m, orientation, delta):
    """Rotate about the moving centre using a spatial (left) rotation increment."""
    r = np.asarray(orientation, dtype=float)
    if (r.shape != (3, 3) or not np.allclose(r.T @ r, np.eye(3), rtol=0, atol=1e-10)
            or np.linalg.det(r) <= 0):
        raise ValueError("expected a proper orientation")
    change = to_world(frame, delta)
    angle = hypot(*change[3:])
    if angle:
        x, y, z = change[3:]/angle
        k = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
        r = (np.eye(3) + sin(angle)*k + (1-cos(angle))*(k @ k)) @ r
    center = _vec3(center_world_m)
    return center + change[:3], r


def local_wrench(frame, world: Wrench, old_world_m, new_world_m):
    """Shift world moment before expressing both vectors in the task basis."""
    return world.shift(old_world_m, new_world_m).task(frame)


def world_wrench(frame, local: Wrench, old_world_m, new_world_m):
    world = Wrench(frame.vector_to_world(local.force), frame.vector_to_world(local.moment))
    return world.shift(old_world_m, new_world_m)
