"""Independent contact scoring. True poses, point loads and IDs stay in this module."""
import numpy as np
from scipy.spatial.transform import Rotation

from .a3_theorem import (D12_FIXTURE, EPS_F, EPS_TAU, Z_MM, Band, bands,
                         bearing, boundary_distance, estimate, invert, pad, separate, wrap)


def rotation(pose):
    return Rotation.from_quat(np.roll(pose[3:], -1))


def yaw(pose):
    return float(rotation(pose).as_euler("xyz", degrees=True)[2])


def contact_center(frame):
    """Normal-load centroid, including all strictly positive loaded contact points."""
    return np.average(frame.arms, weights=frame.normals, axis=0)


def angle_steps(win, frame, center, corr, mode):
    # A signed telescoping path. More than one contributor may cancel another.
    local = rotation(frame.pose).inv().apply(frame.arms)
    flat = Rotation.from_euler("z", yaw(frame.pose), degrees=True).apply(local)
    anchor = flat[frame.normals.argmax()]
    flat_center = np.average(flat, weights=frame.normals, axis=0)
    pure = frame.clean.copy()
    pure[3:] -= frame.torques.sum(axis=0)
    measured = frame.measured
    median = np.median([s.measured for s in win.frames], axis=0)
    # Original A2 used the nominal fixture top minus arrived height.
    z = float(np.median([s.pose[2] for s in win.frames]))
    old_z = Z_MM if win.legacy else (30. if win.group == "G1" or
                                      (win.group == "G3" and z >= 45.) else 20.)-z
    stages = [anchor, flat_center, center, invert(pure, center[2]), invert(pure),
              invert(frame.clean), invert(measured), invert(median), invert(median, old_z)]
    angles = np.array([corr, *map(bearing, stages)])
    changes = wrap(np.diff(angles))
    names = ("flat_anchor_geom_deg", "multipoint_centroid_deg", "tilt_projection_deg",
             "multipoint_wrench_deg", "height_force_deg", "intrinsic_torque_deg",
             "sensor_deg", "window_median_deg", "legacy_height_deg")
    original = abs(wrap(angles[-1]-corr))
    if win.legacy_err is not None:
        np.testing.assert_allclose(original, win.legacy_err, atol=1e-8)
    return dict(zip(names, changes)) | dict(
        tilt_height_mm=center[2]-flat_center[2], local_height_mm=flat_center[2]-Z_MM,
        centroid_from_peak_mm=np.linalg.norm(center[:2]-frame.arms[frame.normals.argmax(), :2]),
        legacy_direct_err_deg=original,
        legacy_mapped_err_deg=abs(wrap(angles[-1]-corr+(180 if mode == "rim" else 0))),
        median_z_arm_mm=old_z, selected_frames=len(win.frames),
        multipoint_frames=sum(len(s.modes) > 1 for s in win.frames))


def score(win):
    base = dict(case=win.case, group=win.group, contact_ms=win.tau,
                key=win.fixture.key if win.fixture else f"H{win.height}",
                prefix_sha256=win.digest, legacy_status=win.legacy,
                legacy_error_deg=win.legacy_err, trigger=bool(win.frames))
    if not win.frames:
        return base
    # One real frame per trigger. A componentwise median is not a physical sample.
    frame = win.frames[-1]
    w = frame.measured
    fixture = win.fixture or D12_FIXTURE
    geometry = bands(fixture)
    candidates = {m: (estimate(w, b), estimate(w, b, False)) for m, b in geometry.items()}
    if win.group == "G3":
        base.update(separate(w, geometry["post"], geometry["rim"]))
        # Sensitivity: restrict contact to both edges (excludes top patches).
        narrow = separate(w, Band(geometry["post"].lo, 25.+pad(25.)),
                          Band(31.-pad(geometry["rim"].hi), geometry["rim"].hi))
        base["edge_only_margin_mm"] = narrow["separation_margin_mm"]
    # Only below this line is any contact truth consulted. It selects which
    # precomputed conditional bound to audit, never which mode to predict.
    modes = set(frame.modes)
    if not modes or not modes <= set(geometry):
        raise ValueError(f"unexpected contact {win.case}: {modes}")
    mode = next(iter(modes)) if len(modes) == 1 else "mixed"
    if mode == "mixed":
        band = Band(min(b.lo for b in geometry.values()), max(b.hi for b in geometry.values()))
        est, flat = estimate(w, band), estimate(w, band, False)
    else:
        band = geometry[mode]
        est, flat = candidates[mode]
    if win.group == "G3":
        unique = base["mode_result"] in ("post", "rim")
        base.update(mode_covered=all(base[m+"_compatible"] for m in modes),
                    false_unique=unique and base["mode_result"] != mode)
    center = contact_center(frame)
    az = bearing(center)
    corr = bearing(-win.initial[:2])
    inferred = bearing(est.xy)
    offset = wrap(az-corr)
    angular = abs(wrap(inferred-az))
    direct = abs(wrap(inferred-corr))
    error = np.linalg.norm(est.xy-center[:2])
    sign_fix = 180 if mode == "rim" else 0.
    noise = w-frame.clean
    twist = frame.torques.sum(axis=0)
    eps_f = np.linalg.norm(noise[:3])
    eps_tau = np.linalg.norm(noise[3:])
    effective = np.linalg.norm(noise[3:]+twist)
    az_bound = est.alpha
    zerr = center[2]-Z_MM
    radial = np.linalg.norm(center[:2])
    noise_ok = eps_f <= EPS_F and effective <= EPS_TAU
    eligible = (len(frame.modes) == 1 and noise_ok and abs(zerr) <= est.dz
                and band.lo <= radial <= band.hi)
    result = dict(base, tick=frame.tick, n_contacts=len(frame.modes),
                  is_multipoint=len(frame.modes) > 1, true_mode=mode, measured_fz_N=w[2],
                  measured_fxy_N=np.linalg.norm(w[:2]), clean_fxy_N=np.linalg.norm(frame.clean[:2]),
                  tangential_xy_N=np.linalg.norm(frame.friction.sum(axis=0)[:2]),
                  noise_f_N=eps_f, noise_tau_Nm=eps_tau,
                  intrinsic_tau_Nm=np.linalg.norm(twist), effective_tau_Nm=effective,
                  noise_ok=noise_ok, single_premises=eligible,
                  tilt_deg=np.degrees(np.arccos(np.clip(rotation(frame.pose).as_matrix()[2, 2], -1., 1.))),
                  center_x_mm=center[0], center_y_mm=center[1], center_z_mm=center[2],
                  height_err_mm=zerr, dz_bound_mm=est.dz, r_min_mm=band.lo, r_max_mm=band.hi,
                  estimated_x_mm=est.xy[0], estimated_y_mm=est.xy[1],
                  true_contact_deg=az, estimated_contact_deg=inferred, correction_deg=corr,
                  contact_point_err_mm=error, contact_azimuth_err_deg=angular,
                  geom_offset_deg=offset, correction_dir_err_deg=direct,
                  mapped_geom_deg=wrap(offset+sign_fix), mapped_correction_deg=abs(wrap(inferred+sign_fix-corr)),
                  rho_bound_mm=est.rho, alpha_bound_deg=az_bound, covered_contact=error <= est.rho,
                  covered_azimuth=angular <= az_bound if az_bound is not None else None,
                  covered_correction=direct <= az_bound+abs(offset) if az_bound is not None else None,
                  rho_zero_mm=flat.rho, alpha_zero_deg=flat.alpha, covered_zero=error <= flat.rho,
                  covered_zero_azimuth=angular <= flat.alpha if flat.alpha is not None else None)
    if win.group in ("G2", "G4"):
        for name, pose in (("initial", win.initial), ("frame", frame.pose)):
            dist = boundary_distance(fixture, est.xy, pose[:2], yaw(pose))
            result[name+"_patch_empty"] = not np.isfinite(dist)
            result[name+"_patch_distance_mm"] = dist if np.isfinite(dist) else None
            result[name+"_state_covered"] = dist <= est.rho
    result.update(angle_steps(win, frame, center, corr, mode))
    return result
