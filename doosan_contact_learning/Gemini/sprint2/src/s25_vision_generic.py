"""Offline polygon adapter. Stage 1 and optimizers mirrored from frozen B3.3."""
from typing import Any
import numpy as np
from scipy import optimize, ndimage
from scipy.spatial import cKDTree
try:
    import cv2
except ModuleNotFoundError:
    # Resolve the registered PY10 wheel read-only on the matching Windows ABI.
    import sys
    from pathlib import Path
    registry=Path.home()/".conda"/"environments.txt"
    site,=[Path(x)/"Lib/site-packages" for x in registry.read_text().splitlines()
           if Path(x).name=="PY10" and Path(x).is_dir()]
    sys.path.append(str(site))
    try:
        import cv2
    finally:
        sys.path.remove(str(site))
import b3_cad25d_reg as reg
from b3_cad25d_reg import CadTopModel, compute_edge_fields, project_points_pinhole
from b32b_diagnostics import K,D,OPTIONS,plane_points,CAD
import b33_v21 as frozen
from b33_v21 import segment_top_face_from_depth, runner

if not reg.HAS_CV2:
    from types import FunctionType
    edge=reg.compute_edge_fields
    compute_edge_fields=FunctionType(edge.__code__,dict(edge.__globals__,cv2=cv2,HAS_CV2=True),
                                     edge.__name__,edge.__defaults__,edge.__closure__)
    compute_edge_fields.__kwdefaults__=edge.__kwdefaults__


def build_polygon_cad_model(outer_vertices_mm, height_mm, inner_loops_mm=(), sample_step_mm=0.5):
    """Canonical coordinates in mm, convex loops, holes strictly inside outer."""
    if not (0 < height_mm < np.inf and 0 < sample_step_mm < np.inf):
        raise ValueError("Invalid height or pitch")
    loops=[]
    area=0.
    moment=np.zeros(2)
    for j,raw in enumerate((outer_vertices_mm,*inner_loops_mm)):
        p=np.array(raw,float)
        if p.ndim!=2 or p.shape[1]!=2 or len(p)<3 or not np.isfinite(p).all():
            raise ValueError("Invalid polygon")
        a,c=reg._polygon_signed_area_and_centroid(p)
        if a<0:
            p=p[::-1].copy()
            a=-a
        e=np.roll(p,-1,axis=0)-p
        n=e[:,[1,0]]*[1.,-1.]
        if a<=1e-9 or min(np.linalg.norm(e,axis=1))<1e-9 or (p@n.T-(n*p).sum(axis=1)>1e-8).any():
            raise ValueError("Expected convex boundary")
        if not j:
            normals,limits=n,(n*p).sum(axis=1)
        elif (p@normals.T>=limits).any() or any(cv2.intersectConvexConvex(
                p.astype('f'),h.astype('f'))[0]>0 for h in loops[1:]):
            raise ValueError("Invalid hole")
        loops.append(p)
        area+=(-a if j else a)
        moment+=(-a if j else a)*c
    points,norms=zip(*(reg._sample_closed_loop(p,sample_step_mm) for p in loops))
    return CadTopModel(height_mm,(0.,0.,height_mm),loops[0],tuple(loops[1:]),moment/area,
                       area,np.vstack(points),np.vstack(norms),float(max(np.linalg.norm(loops[0],axis=1))))


def regions(cad):
    # Sampled segments are ordered. Locate their endpoints without assuming pitch.
    p=cad.outer_vertices_mm
    edges=np.roll(p,-1,axis=0)-p
    pts=cad.sample_points_mm
    masks={"all":np.ones(len(pts),bool)}
    cut=np.zeros(len(pts),bool)
    start=0
    for j,(o,e) in enumerate(zip(p,edges)):
        mask=masks[f"edge{j+1}"]=np.zeros(len(pts),bool)
        rel=pts[start:]-o
        along=rel@e
        good=(along>0)&(along<e@e)&(abs(rel@np.array([-e[1],e[0]]))<1e-7)
        stop=start+int(np.cumprod(good).sum())
        if stop==start:
            raise ValueError("Inconsistent loop sampling")
        mask[start:stop]=True
        start=stop
        if min(abs(e))>1e-8:
            cut|=mask
    masks["outer"]=np.arange(len(pts))<start
    if cut.any():
        masks["chamfer"]=cut
    if len(cad.inner_loops_mm):
        masks["hole"]=~masks["outer"]
    return masks


def diagnostics(img, result, cad):
    pose = result["T_cam_part"]
    roi = result["roi_bbox_uv"]
    fields = compute_edge_fields(img, roi, sigma=OPTIONS["edge_sigma"],
                                     canny_thresholds=OPTIONS["canny_thresholds"], use_cv2_canny=True)
    observed = plane_points(np.argwhere(fields["edge_mask"])[:, ::-1] + np.array(roi[:2]), pose)
    points = cad.sample_points_mm
    distances, nearest = cKDTree(observed).query(points)
    # Both loops are CCW. Positive means outward from the enclosed polygon/circle.
    signed = np.sum((observed[nearest] - points) * cad.sample_normals, axis=1)
    report = {}
    for name, mask in regions(cad).items():
        d, s = distances[mask], signed[mask]
        report[name] = dict(n=len(d), r050=float(np.mean(d <= .5)), r075=float(np.mean(d <= .75)),
                            r100=float(np.mean(d <= 1)), median=float(np.median(d)),
                            p95=float(np.percentile(d, 95)), maximum=float(d.max()),
                            signed_median=float(np.median(s)), signed_mean=float(s.mean()))
    return report


def _estimate(
    image: np.ndarray,
    depth_mm: np.ndarray,
    cad: CadTopModel,
    K: np.ndarray,
    dist_coeffs: np.ndarray | None = None,
    *,

    use_cv2_canny: bool = False,
    orient_weight: float = 2.0,
    coarse_yaw_step_deg: float = 5.0,
    roi_pad_px: int = 55,
    local_radius_mm: float | None = None,
    edge_sigma: float = 1.2,
    canny_thresholds: tuple[int, int] | None = None,
    variant=0,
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

    masks = regions(cad)
    gradients = {}
    if variant in (2,3):
        gray = cv2.cvtColor(image[v0:v1,u0:u1], cv2.COLOR_BGR2GRAY).astype(float)
        for tau in (10.,4.):
            # Match the previous truncation radius to a three-sigma support.
            sigma = tau/3
            smooth = cv2.GaussianBlur(gray,(0,0),sigma)
            gradients[tau] = [cv2.Sobel(smooth,-1,i,1-i,scale=sigma*np.sqrt(2*np.pi)/8)
                              for i in (1,0)]

    def _project_and_eval(tx: float, ty: float, theta_rad: float, tau_px: float, subpixel: bool, vector=False):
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
        if subpixel and gradients:
            # Bilinear directional contrast. Smooth saturation at one third
            # of the luminance range limits influence of high-contrast clutter.
            gx,gy = [ndimage.map_coordinates(g,[v_rel,u_rel],order=1,mode="constant")
                     for g in gradients[tau_px]]
            loss = tau_px*(1-np.tanh(np.abs(gx*nu+gy*nv)/85.))
            return loss if vector else float(loss.mean())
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
        loss = d_trunc + orient_weight * orient_loss
        return loss if vector else float(np.mean(loss))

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
    if variant in (1,3):
        pts_cad = pts_cad[masks["outer"]]
        nrm_cad = nrm_cad[masks["outer"]]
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

    rival=runner(minima,best_cost,theta_deg,tx_f,ty_f,coarse_inits,order,_project_and_eval)
    t=np.eye(4)
    c,s=np.cos(rad_f),np.sin(rad_f)
    t[:2,:2]=[[c,-s],[s,c]]
    t[:2,3]=tx_f,ty_f
    return dict(**rival,T_cam_part=T_cam_plane@t,roi_bbox_uv=fields["roi_bbox_uv"],
                pose_plane=dict(x_mm=tx_f,y_mm=ty_f,theta_deg=theta_deg),score=best_cost,
                **{k:depth_info[k] for k in ("measured_height_mm","height_std_mm",
                   "top_pixel_count","top_z_cam_mm")}),_project_and_eval


def gate(metrics,gap):
    # Feed neutral support for absent features, leaving every applicable test unchanged.
    r={"chamfer":{"r075":1.},"hole":{"r075":1.},**metrics}
    return frozen.gate(r,gap)


def register(image,z,cad=CAD,variant=0,profiles=False):
    if variant not in range(4):
        raise ValueError("Unknown variant")
    fit,evaluate=_estimate(image,z,cad,K,D,variant=variant,**OPTIONS)
    m=diagnostics(image,fit,cad)
    t=fit["T_cam_part"]
    uv=project_points_pinhole(cad.sample_points_mm@t[:3,:2].T+t[:3,3],K,D)
    u,v,x,y=fit["roi_bbox_uv"]
    support=float(fit["top_pixel_count"]*fit["top_z_cam_mm"]**2/(K[0,0]*K[1,1]*cad.solid_area_mm2))
    reasons=gate(m,fit["gap"])
    if not .5<=support<=1.25:
        reasons.append("depth_support")
    if not ((uv[:,0]>=u)&(uv[:,0]<=x-1)&(uv[:,1]>=v)&(uv[:,1]<=y-1)).all():
        reasons.append("roi_clipped")
    h=fit["measured_height_mm"]
    sd=fit["height_std_mm"]
    failed=frozen.acceptance(dict(regions=m,reasons=reasons,height=h,sd=sd))
    if cad is not CAD:
        failed=[f for f in failed if f!="height"]
        if abs(h-cad.height_mm)>3:
            failed.append("height")
    pose=fit["pose_plane"]
    costs=np.array([evaluate(pose["x_mm"],pose["y_mm"],np.radians(pose["theta_deg"]+a),
                             4.,True,True) for a in OFFSETS])
    curves={"objective":costs.mean(axis=1)}
    if profiles:
        masks=regions(cad)
        for key in ("all","outer","chamfer"):
            if key in masks:
                curves[key]=costs[:,masks[key][:costs.shape[1]]].mean(axis=1)
    return dict(pose=t if not failed else None,diagnostic_pose=t,reasons=failed,regions=m,
                confidence_ok=not reasons,gap=fit["gap"],score=fit["score"],depth_support=support,
                yaw=pose["theta_deg"],curves=curves,height=h,sd=sd)


OFFSETS=np.arange(-60,61)/20.


def valleys(cost):
    idx=np.flatnonzero((cost[1:-1]<cost[:-2])&(cost[1:-1]<=cost[2:]))+1
    order=idx[np.argsort(cost[idx])]
    return dict(secondary=len(order)>1,delta=float(cost[order[1]]-cost[order[0]]) if len(order)>1 else None,
                offsets_deg=OFFSETS[order].tolist())
