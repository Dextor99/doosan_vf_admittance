"""Known local goals for interface tests only. No simulator state or episode metadata."""
from dataclasses import dataclass

from experiments.decision_data import FRAMES


@dataclass(frozen=True)
class Description:
    frame: str
    reference_point: str
    target_m: tuple
    advance_axis: tuple
    contact_n: tuple
    scale_m: float
    scale_rad: float = 0.
    dof_mask: tuple = (1, 1, 1, 0, 0, 0)


def describe(task_id):
    # The target is a local waypoint. Surface +X is tangent, +Z is approach.
    goals = {
        "peg": ((0., 0., .005), (0, 0, 1), (.02, .1), .0001),
        "surface": ((.010, 0., 0.), (1, 0, 0), (.2, .4), .0002),
        "placement": ((0., 0., .003), (0, 0, 1), (.1, .2), .00008),
    }
    if task_id not in goals:
        raise ValueError("unknown task")
    return Description(*FRAMES[task_id], *goals[task_id])
