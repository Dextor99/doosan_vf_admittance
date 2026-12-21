"""Static peg and bore geometry check. Units in the XML and API are SI."""
import mujoco

from .fixture import (
    BORE_RADIUS, CLEARANCE, PEG_HALF_LENGTH_M, PEG_RADIUS, PLATE_HALF_THICKNESS_M,
    StraightBore,
)


def model_xml(*, timestep_s=None):
    """Original 32-segment geometry used for the T02 and T05 baselines."""
    return StraightBore().xml(timestep_s=timestep_s)


def contacts(model, x, y, z):
    data = mujoco.MjData(model)
    data.qpos[:] = (x, y, z)
    mujoco.mj_forward(model, data)
    return int(data.ncon)


def check_geometry(model):
    samples = []
    for i in range(-20, 21):
        samples.append((0.0, 0.0, i / 1000, False))
    for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
        for scale in (0.8, 1.2):
            d = scale * CLEARANCE
            samples.append((dx*d, dy*d, 0.0, scale > 1))
    results = []
    for x, y, z, expected in samples:
        count = contacts(model, x, y, z)
        results.append(dict(x_m=x, y_m=y, z_m=z, expected_contact=expected,
                            contacts=count, passed=(count > 0) == expected))
    return results
