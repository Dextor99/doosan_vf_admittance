"""Isolated B3.2b variant of f122230 segmentation and registration. No device I/O."""
from typing import Any

import numpy as np
from scipy import ndimage, optimize

from b3_cad25d_reg import (CadTopModel, _fit_plane_ransac, _build_plane_frame, compute_edge_fields,
                           project_points_pinhole, wrap_angle_deg, evaluate_relative_motion_errors as legacy_errors)
from b32b_diagnostics import diagnostics

def clustered_mask(labels, valid, x, y, depth, fx, fy, expected):
    """Union nearby supports only when the full 3D hull and physical area agree."""
    from scipy.spatial import ConvexHull, distance
    items = []
    for label in np.flatnonzero(np.bincount(labels.ravel()) >= 200):
        if not label:
            continue
        v, u = np.where((labels == label) & valid)
        if len(v) < 200:
            continue
        z = depth[v, u]
        area = float(np.sum(z*z)/(fx*fy))
        cloud = np.column_stack([x[v, u], y[v, u], z])
        hull = ConvexHull(cloud, qhull_options="QJ").vertices
        items.append((label, area, cloud[hull]))
    if not items:
        raise RuntimeError("no_supported_components")
    items.sort(key=lambda part: -part[1])
    candidates = []
    for first in items:
        group = [first[0]]
        area, shell = first[1:]
        for label, extra, hull in items:
            if label in group or area+extra > 1.25*expected:
                continue
            both = np.vstack((shell, hull))
            if distance.pdist(both).max() > 105:
                continue
            if distance.cdist(shell, hull).min() > 20:
                continue
            area += extra
            group.append(label)
            shell = both
        if .50*expected <= area <= 1.25*expected:
            candidates.append((abs(area-expected), group))
    if not candidates:
        raise RuntimeError("incompatible_top_area")
    group = min(candidates)[1]
    return np.isin(labels, group), len(group)


def cad_roi(origin, axes, radius, pad, k, dist, w, h):
    angle = np.arange(720)*np.pi/360
    ring = radius*np.column_stack((np.cos(angle), np.sin(angle)))
    uv = project_points_pinhole(origin + ring @ axes[:3, :2].T, k, dist)
    lo = np.floor(uv.min(axis=0)).astype(int) - pad
    hi = np.ceil(uv.max(axis=0)).astype(int) + pad + 1
    return (max(0, int(lo[0])), max(0, int(lo[1])), min(w, int(hi[0])), min(h, int(hi[1])))


def segment_top_face_from_depth(
    depth_mm: np.ndarray,
    K: np.ndarray,
    part_height_mm: float,
    *,
    expected_area_mm2: float,
    radius_mm: float,
    min_depth_mm: float = 80.0,
    max_depth_mm: float = 1500.0,
    table_inlier_tol_mm: float = 4.0,
    top_height_tol_mm: float = 7.0,
    roi_pad_px: int = 50,
    dist_coeffs: np.ndarray | None = None,
    local_radius_mm: float | None = None,
) -> dict[str, Any]:
    """Fit table plane from depth and segment the elevated part top face + ROI."""
    depth = np.asarray(depth_mm, dtype=np.float64)
    if depth.ndim != 2:
        raise ValueError("depth_mm must be 2D (H, W)")
    H, W = depth.shape
    fx, fy, cx, cy = K[0, 0], K[1, 1], K[0, 2], K[1, 2]

    valid = np.isfinite(depth) & (depth >= min_depth_mm) & (depth <= max_depth_mm)
    stride = max(1, min(H, W) // 160)
    vs_sub, us_sub = np.where(valid[::stride, ::stride])
    vs_sub = vs_sub * stride
    us_sub = us_sub * stride
    zs_sub = depth[vs_sub, us_sub]
    vv, uu = np.indices((H, W), dtype=np.float64)
    rx, ry = (uu - cx) / fx, (vv - cy) / fy
    if dist_coeffs is not None and np.any(dist_coeffs):
        # Invert the lens model on rays. RGB and aligned Z retain their original pixel indices.
        k1, k2, p1, p2, k3 = np.pad(np.ravel(dist_coeffs), (0, 5))[:5]
        xd, yd = rx, ry
        for _ in range(6):
            r2 = rx**2 + ry**2
            radial = 1 + r2 * (k1 + r2 * (k2 + r2 * k3))
            rx, ry = ((xd - 2*p1*rx*ry - p2*(r2 + 2*rx**2)) / radial,
                      (yd - 2*p2*rx*ry - p1*(r2 + 2*ry**2)) / radial)
    X_map, Y_map = rx * depth, ry * depth
    pts_sub = np.column_stack([X_map[vs_sub, us_sub], Y_map[vs_sub, us_sub], zs_sub])

    n_up, d_table = _fit_plane_ransac(pts_sub, inlier_tol_mm=table_inlier_tol_mm)

    # Compute height above table plane for all valid pixels
    h_map = n_up[0] * X_map + n_up[1] * Y_map + n_up[2] * depth + d_table

    cand_mask = valid & (np.abs(h_map - part_height_mm) <= top_height_tol_mm)
    cand_mask = ndimage.binary_opening(cand_mask, structure=np.ones((3, 3)))
    cand_mask = ndimage.binary_closing(cand_mask, structure=np.ones((5, 5)))

    labels, _ = ndimage.label(cand_mask)
    footprint, count = clustered_mask(labels, valid & (np.abs(h_map-part_height_mm) <= top_height_tol_mm),
                                      X_map, Y_map, depth, fx, fy, expected_area_mm2)
    if local_radius_mm is not None:
        # Local support disc rejects distant table warp and recessed extrusion tracks.
        cy0, cx0 = np.mean(np.argwhere(footprint), axis=0)
        radius = np.hypot((uu-cx0)/fx, (vv-cy0)/fy) * d_table
        nearby = valid & (radius < local_radius_mm) & (np.abs(h_map) < 9)
        support = np.column_stack([X_map[nearby], Y_map[nearby], depth[nearby]])[::8]
        if len(support) < 200:
            raise RuntimeError("Insufficient local table support")
        n_up, d_table = _fit_plane_ransac(support, inlier_tol_mm=2.0)
        if -n_up[2] < 0.94:
            raise RuntimeError("Local support plane is not approximately horizontal")
        h_map = n_up[0]*X_map + n_up[1]*Y_map + n_up[2]*depth + d_table
    # Morphology connects components but cannot supply missing depth measurements.
    top_mask = footprint & valid & (np.abs(h_map - part_height_mm) <= top_height_tol_mm)
    if int(np.count_nonzero(top_mask)) < 50:
        raise RuntimeError("segmented top-face component is too small")

    top_pts = np.column_stack([X_map[top_mask], Y_map[top_mask], depth[top_mask]])
    h_vals = h_map[top_mask]
    h_meas = float(np.median(h_vals))
    h_std = float(np.std(h_vals))

    # Project 3D centroid strictly onto the nominal parallel top plane at h = h_meas
    c3 = np.mean(top_pts, axis=0)
    h_c3 = float(np.dot(n_up, c3) + d_table)
    origin_top = c3 + (h_meas - h_c3) * n_up
    T_cam_plane = _build_plane_frame(origin_top, n_up)

    bbox = cad_roi(origin_top, T_cam_plane, radius_mm, roi_pad_px, K, dist_coeffs, W, H)

    return {
        "T_cam_plane": T_cam_plane,
        "table_normal_up": n_up,
        "table_d_mm": float(d_table),
        "measured_height_mm": h_meas,
        "height_std_mm": h_std,
        "top_z_cam_mm": float(origin_top[2]),
        "top_pixel_count": int(np.count_nonzero(top_mask)),
        "roi_bbox_uv": bbox,
        "components": count,
        "top_mask": top_mask,
    }


def _estimate(
    image: np.ndarray,
    depth_mm: np.ndarray,
    cad: CadTopModel,
    K: np.ndarray,
    dist_coeffs: np.ndarray | None = None,
    *,
    T_base_cam: np.ndarray | None = None,
    use_cv2_canny: bool = False,
    orient_weight: float = 2.0,
    coarse_yaw_step_deg: float = 5.0,
    roi_pad_px: int = 55,
    local_radius_mm: float | None = None,
    edge_sigma: float = 1.2,
    canny_thresholds: tuple[int, int] | None = None,
    return_support: bool = False,
) -> dict[str, Any]:
    """Run Route B 2.5D registration: depth top-plane segmentation + oriented RGB Chamfer."""
    K_mat = np.asarray(K, dtype=np.float64).reshape(3, 3)
    dist = None if dist_coeffs is None else np.asarray(dist_coeffs, dtype=np.float64).ravel()

    depth_info = segment_top_face_from_depth(
        depth_mm,
        K_mat,
        cad.height_mm,
        expected_area_mm2=cad.solid_area_mm2,
        radius_mm=cad.radius_max_mm,
        roi_pad_px=roi_pad_px,
        dist_coeffs=dist,
        local_radius_mm=local_radius_mm,
    )
    T_cam_plane = depth_info["T_cam_plane"]
    x_ax = T_cam_plane[:3, 0]
    y_ax = T_cam_plane[:3, 1]
    o_pl = T_cam_plane[:3, 3]

    fields = compute_edge_fields(image, depth_info["roi_bbox_uv"], use_cv2_canny=use_cv2_canny,
                                 sigma=edge_sigma, canny_thresholds=canny_thresholds)
    u0, v0, u1, v1 = fields["roi_bbox_uv"]
    roi_h, roi_w = fields["dt_px"].shape
    dt_px = fields["dt_px"]
    n_ux = fields["nearest_ux"]
    n_uy = fields["nearest_uy"]

    pts_cad = cad.sample_points_mm
    nrm_cad = cad.sample_normals
    solid_c = cad.solid_centroid_mm

    def _project_and_eval(tx: float, ty: float, theta_rad: float, tau_px: float, subpixel: bool) -> float:
        c, s = np.cos(theta_rad), np.sin(theta_rad)
        px = c * pts_cad[:, 0] - s * pts_cad[:, 1] + tx
        py = s * pts_cad[:, 0] + c * pts_cad[:, 1] + ty
        P_cam = o_pl[None, :] + px[:, None] * x_ax[None, :] + py[:, None] * y_ax[None, :]
        uv = project_points_pinhole(P_cam, K_mat, dist)
        u_rel = uv[:, 0] - u0
        v_rel = uv[:, 1] - v0

        # Project slightly offset normal points to get exact perspective normal in image
        nx_p = c * nrm_cad[:, 0] - s * nrm_cad[:, 1]
        ny_p = s * nrm_cad[:, 0] + c * nrm_cad[:, 1]
        P_off = P_cam + 0.5 * (nx_p[:, None] * x_ax[None, :] + ny_p[:, None] * y_ax[None, :])
        uv_off = project_points_pinhole(P_off, K_mat, dist)
        duv = uv_off - uv
        dlen = np.maximum(np.hypot(duv[:, 0], duv[:, 1]), 1e-9)
        nu = duv[:, 0] / dlen
        nv = duv[:, 1] / dlen

        inside = (u_rel >= 0.0) & (u_rel <= roi_w - 1.0) & (v_rel >= 0.0) & (v_rel <= roi_h - 1.0)
        if subpixel:
            d = ndimage.map_coordinates(dt_px, [v_rel, u_rel], order=1, mode="constant", cval=tau_px)
        else:
            ui = np.clip(np.rint(u_rel).astype(int), 0, roi_w - 1)
            vi = np.clip(np.rint(v_rel).astype(int), 0, roi_h - 1)
            d = np.where(inside, dt_px[vi, ui], tau_px)

        d_trunc = np.minimum(d, tau_px)
        # Polarity-invariant orientation mismatch at nearest edge
        ui_n = np.clip(np.rint(u_rel).astype(int), 0, roi_w - 1)
        vi_n = np.clip(np.rint(v_rel).astype(int), 0, roi_h - 1)
        dot_abs = np.abs(nu * n_ux[vi_n, ui_n] + nv * n_uy[vi_n, ui_n])
        orient_loss = np.where(inside & (d <= tau_px), 1.0 - dot_abs, 1.0)
        return float(np.mean(d_trunc + orient_weight * orient_loss))

    # Stage 1: Coarse 360-deg yaw scan anchored at solid-face centroid
    yaws_deg = np.arange(0.0, 360.0, coarse_yaw_step_deg)
    coarse_scores = np.empty(len(yaws_deg), dtype=np.float64)
    coarse_inits = []
    for i, deg in enumerate(yaws_deg):
        rad = np.radians(deg)
        c, s = np.cos(rad), np.sin(rad)
        tx0 = -(c * solid_c[0] - s * solid_c[1])
        ty0 = -(s * solid_c[0] + c * solid_c[1])
        coarse_inits.append((tx0, ty0, rad))
        coarse_scores[i] = _project_and_eval(tx0, ty0, rad, tau_px=15.0, subpixel=False)

    # Pick top 4 well-separated yaw candidates (>= 20 deg apart)
    order = np.argsort(coarse_scores)
    seeds: list[tuple[float, float, float]] = []
    seed_degs: list[float] = []
    for idx in order:
        deg = float(yaws_deg[idx])
        if all(abs(((deg - sd + 180.0) % 360.0) - 180.0) >= 20.0 for sd in seed_degs):
            seeds.append(coarse_inits[idx])
            seed_degs.append(deg)
            if len(seeds) >= 4:
                break

    # Stage 2: Continuous multi-start subpixel refinement (wide tau -> tight tau)
    minima = []
    best_cost = np.inf
    best_x = np.array(seeds[0], dtype=np.float64)
    for tx0, ty0, rad0 in seeds:
        res1 = optimize.minimize(
            lambda x: _project_and_eval(x[0], x[1], x[2], tau_px=10.0, subpixel=True),
            x0=np.array([tx0, ty0, rad0], dtype=np.float64),
            method="Powell",
            options={"xtol": 1e-2, "ftol": 1e-3, "maxiter": 120},
        )
        res2 = optimize.minimize(
            lambda x: _project_and_eval(x[0], x[1], x[2], tau_px=4.0, subpixel=True),
            x0=res1.x,
            method="Nelder-Mead",
            options={"xatol": 1e-3, "fatol": 1e-4, "maxiter": 250},
        )
        minima.append((float(res2.fun), float(np.degrees(res2.x[2]))))
        if float(res2.fun) < best_cost:
            best_cost = float(res2.fun)
            best_x = res2.x.copy()

    tx_f, ty_f, rad_f = float(best_x[0]), float(best_x[1]), float(best_x[2])
    theta_deg = float(((np.degrees(rad_f) + 180.0) % 360.0) - 180.0)

    # Final diagnostics
    c, s = np.cos(rad_f), np.sin(rad_f)
    px = c * pts_cad[:, 0] - s * pts_cad[:, 1] + tx_f
    py = s * pts_cad[:, 0] + c * pts_cad[:, 1] + ty_f
    P_cam = o_pl[None, :] + px[:, None] * x_ax[None, :] + py[:, None] * y_ax[None, :]
    uv_final = project_points_pinhole(P_cam, K_mat, dist)
    d_final = ndimage.map_coordinates(
        dt_px, [uv_final[:, 1] - v0, uv_final[:, 0] - u0], order=1, mode="constant", cval=20.0
    )

    Rz = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]], dtype=np.float64)
    T_plane_part = np.eye(4, dtype=np.float64)
    T_plane_part[:3, :3] = Rz
    T_plane_part[:3, 3] = [tx_f, ty_f, 0.0]
    T_cam_part = T_cam_plane @ T_plane_part

    rivals = [loss for loss, angle in minima if abs(wrap_angle_deg(angle-theta_deg)) >= 20]
    result: dict[str, Any] = {
        "components": depth_info["components"],
        "runner_up": min(rivals) if rivals else None,
        "gap": (min(rivals) - best_cost) / max(min(rivals), 1e-9) if rivals else None,
        "T_cam_part": T_cam_part,
        "pose_plane": {"x_mm": tx_f, "y_mm": ty_f, "theta_deg": theta_deg},
        "score": best_cost,
        "inlier_ratio_2px": float(np.mean(d_final <= 2.0)),
        "median_edge_dist_px": float(np.median(d_final)),
        "p95_edge_dist_px": float(np.percentile(d_final, 95)),
        "top_z_cam_mm": depth_info["top_z_cam_mm"],
        "measured_height_mm": depth_info["measured_height_mm"],
        "height_std_mm": depth_info["height_std_mm"],
        "top_pixel_count": depth_info["top_pixel_count"],
        "table_d_mm": depth_info["table_d_mm"],
        "table_normal_up": depth_info["table_normal_up"].tolist(),
        "roi_bbox_uv": depth_info["roi_bbox_uv"],
    }
    if return_support:
        result["top_mask"] = depth_info["top_mask"]
    if T_base_cam is not None:
        T_bc = np.asarray(T_base_cam, dtype=np.float64)
        T_base_part = T_bc @ T_cam_part
        yaw_base_deg = float(np.degrees(np.arctan2(T_base_part[1, 0], T_base_part[0, 0])))
        result["T_base_part"] = T_base_part
        result["pose_base"] = {
            "x_mm": float(T_base_part[0, 3]),
            "y_mm": float(T_base_part[1, 3]),
            "z_mm": float(T_base_part[2, 3]),
            "yaw_deg": yaw_base_deg,
        }
    return result


def gate(regions, gap):
    reasons = []
    for name, limit in (("outer", .80), ("chamfer", .75), ("hole", .60)):
        if not regions[name]["r075"] >= limit:
            reasons.append(name + "_support")
    if not regions["all"]["median"] <= .50:
        reasons.append("median")
    if gap is None or not gap >= .05:
        reasons.append("ambiguous_yaw")
    return reasons


def acceptance(r):
    if "regions" not in r:
        return list(r["reasons"])
    all_points = r["regions"]["all"]
    failed = list(r["reasons"])
    for ok, name in [(all_points["r075"] >= .8, "coverage"), (all_points["p95"] <= 1.2, "p95"),
                     (abs(r["height"]-40.10) <= 3, "height"), (r["sd"] <= 2, "scatter")]:
        if not ok:
            failed.append(name)
    return failed


def register(img, depth_mm):
    from b32b_diagnostics import CAD, K, D, OPTIONS
    try:
        fit = _estimate(img, depth_mm, CAD, K, D, **OPTIONS)
        regions = diagnostics(img, fit)
    except (ValueError, RuntimeError) as error:
        return dict(confidence_ok=False, reasons=[str(error)], pose=None, diagnostic_pose=None)
    reasons = gate(regions, fit["gap"])
    t = fit["T_cam_part"]
    uv = project_points_pinhole(CAD.sample_points_mm @ t[:3,:2].T + t[:3,3], K, D)
    u,v,x,y = fit["roi_bbox_uv"]
    coverage = float(np.mean((uv[:,0]>=u) & (uv[:,0]<=x-1) & (uv[:,1]>=v) & (uv[:,1]<=y-1)))
    support = float(fit["top_pixel_count"] * fit["top_z_cam_mm"]**2 /
                    (K[0,0]*K[1,1]*CAD.solid_area_mm2))
    if not .5 <= support <= 1.25:
        reasons.append("depth_support")
    if coverage < 1:
        reasons.append("roi_clipped")
    return dict(confidence_ok=not reasons, reasons=reasons, regions=regions, gap=fit["gap"],
                depth_support=support, roi_coverage=coverage, height_error_nominal=abs(fit["measured_height_mm"]-40),
                height_error_caliper=abs(fit["measured_height_mm"]-40.10),
                median_px=fit["median_edge_dist_px"], p95_px=fit["p95_edge_dist_px"],
                score=fit["score"], runner_up=fit["runner_up"], components=fit["components"],
                height=fit["measured_height_mm"], sd=fit["height_std_mm"],
                px2=fit["inlier_ratio_2px"], yaw=fit["pose_plane"]["theta_deg"],
                diagnostic_pose=fit["T_cam_part"], pose=None if reasons else fit["T_cam_part"])


def evaluate_relative_motion_errors(est_base_xy_yaw, robot_offsets_xy_yaw, point_ids=None):
    """Stationary target consistency only. No claim of absolute accuracy."""
    out = legacy_errors(est_base_xy_yaw, robot_offsets_xy_yaw, point_ids)
    out["relative_consistency_only"] = True
    if point_ids is not None:
        ids = np.asarray(point_ids)
        def aggregate(rows):
            values = []
            for key in np.unique(ids):
                group = np.asarray(rows)[ids == key]
                circ = np.exp(1j*np.deg2rad(group[:, 2])).mean()
                if abs(circ) < 1e-10:
                    raise ValueError("undefined mean yaw")
                values.append([*group[:, :2].mean(axis=0), np.angle(circ, deg=True)])
            return np.array(values)
        out["multi_frame_mean"] = legacy_errors(aggregate(est_base_xy_yaw),
                                                aggregate(robot_offsets_xy_yaw))["single_frame"]
    return out
