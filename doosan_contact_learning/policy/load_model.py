"""Frozen three-slide peg model. No latent error or branch outcome at inference."""
import numpy as np

VERSION = "peg_affine_v1"
TIMES = (20, 40, 60, 80, 100)
BLOCKS = {"force": slice(0, 3), "moment": slice(3, 6)}
CHANNELS = ("fx_n", "fy_n", "fz_n", "mx_nm", "my_nm", "mz_nm")


def vector(data, shape):
    x = np.asarray(data)
    if x.shape != shape or x.dtype.kind not in "iuf" or not np.isfinite(x).all():
        raise ValueError(f"expected finite numeric shape {shape}")
    return x.astype(float)


def features(view, delta_m, block):
    """Input is the T21 projected view, not a trajectory or a raw sensor stream."""
    wrist = view["wrist"]
    ages = [view[k]["age_s"] for k in ("vision", "wrist", "pose")]
    if (np.any(vector(ages, (3,)) < 0) or np.any(np.array(ages) > [.08, .01, .012])
            or not np.allclose(vector(wrist["relative_s"], (8,)),
                               -.002*np.arange(7, -1, -1)-ages[1], atol=1e-12, rtol=0)):
        raise ValueError("stale observation or invalid history")
    tip = vector(view["vision"]["values"][-1]["tip_m"], (3,))
    loads = vector([v["wrench"] for v in wrist["values"]], (8, 6))
    return np.r_[tip, loads[:, BLOCKS[block]].mean(axis=0), vector(delta_m, (3,))]


def predict(model, mode, ms, view, delta_m):
    """Nominal task-frame wrist [N, N m]. Caller retains every plausible mode."""
    if (model["version"] != VERSION or ms not in TIMES or mode not in model["modes"]):
        raise ValueError("unsupported model, mode or horizon")
    output = []
    for block in BLOCKS:
        params = model["modes"][mode][block]["horizons"][str(ms)]
        z = features(view, delta_m, block)
        output.extend(vector(params["b"], (3,)) + vector(params["H"], (3, 6)) @ z[:6]
                      + vector(params["B"], (3, 3)) @ z[6:])
    return vector(output, (6,))


def geometry_half_width(model, mode, ms, half_width_m):
    """Coordinate-wise radius from a supplied nonnegative box, without calibration."""
    width = vector(half_width_m, (3,))
    if np.any(width < 0) or model["version"] != VERSION or ms not in TIMES:
        raise ValueError("invalid box or model")
    return np.concatenate([abs(vector(model["modes"][mode][block]["horizons"][str(ms)]["C"],
                                      (3, 3))) @ width for block in BLOCKS])


def classify(view, cfg):
    """Use only the delayed vision and filtered wrist values, never scheduled stage."""
    z = view["vision"]["values"][-1]["tip_m"][2]
    force = np.linalg.norm(np.mean([v["wrench"][:3] for v in view["wrist"]["values"]], axis=0))
    band = cfg["depth_band_m"]
    modes = []
    if z <= band:
        modes.append("approach")
    if z >= -band and z <= .001+band and force >= cfg["contact_n"]:
        modes.append("mouth")
    if z >= .001-band:
        modes.append("inside")
    return modes, float(force)
