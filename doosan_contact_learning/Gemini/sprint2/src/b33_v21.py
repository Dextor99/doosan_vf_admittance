"""B3.3 isolated v2.1 estimator, identical V2 optimizer with a rival-only fallback."""
from typing import Any

import numpy as np
from scipy import optimize, ndimage
from b3_cad25d_reg import (CadTopModel, compute_edge_fields, project_points_pinhole,
                           wrap_angle_deg)
from b32b_v2 import gate, acceptance, segment_top_face_from_depth
from b32b_diagnostics import diagnostics


def runner(minima, best, theta, tx, ty, coarse, order, evaluate):
    rivals = [loss for loss, a in minima if abs(wrap_angle_deg(a-theta)) >= 20]
    unanimous = len(minima) == 4 and all(abs(wrap_angle_deg(a-theta)) < 20 for _,a in minima)
    source = "refined"
    if not rivals and unanimous:
        idx = next(i for i in order if abs(wrap_angle_deg(np.degrees(coarse[i][2])-theta)) >= 20)
        alternatives = (coarse[idx], (tx, ty, np.deg2rad(theta+180)))
        rivals = [float(evaluate(*p, tau_px=4.0, subpixel=True)) for p in alternatives]
        source = "coarse_and_180_fallback"
    second = min(rivals) if rivals and np.isfinite(rivals).all() else None
    gap = None if second is None else (second-best)/max(second, 1e-9)
    return dict(runner_up=second, gap=gap, rival_source=source, unanimous_starts=unanimous)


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

    rival = runner(minima, best_cost, theta_deg, tx_f, ty_f, coarse_inits, order, _project_and_eval)
    result: dict[str, Any] = {
        "components": depth_info["components"],
        **rival,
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
                score=fit["score"], runner_up=fit["runner_up"], rival_source=fit["rival_source"],
                unanimous_starts=fit["unanimous_starts"], components=fit["components"],
                height=fit["measured_height_mm"], sd=fit["height_std_mm"],
                px2=fit["inlier_ratio_2px"], yaw=fit["pose_plane"]["theta_deg"],
                diagnostic_pose=fit["T_cam_part"], pose=None if reasons else fit["T_cam_part"])
