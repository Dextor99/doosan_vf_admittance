"""S2-B3 Route B: 2.5D hybrid CAD registration (depth plane + RGB contour).

Pipeline:
1. Extract exact top-face outer/inner closed contours and solid area centroid
   from a CAD STL file (e.g., `model/model1.stl`, 62x86x40 mm D-part + phi50 bore).
2. Segment the table plane and elevated part top-face plane from an aligned
   depth map, yielding an exact 3D top-plane local frame and tight RGB ROI.
3. Compute RGB subpixel-accurate edge distance transform + gradient orientation
   field (polarity-invariant: handles bright/dark plastics or metals).
4. Coarse-to-fine oriented Chamfer registration on the 3D top plane with exact
   perspective + Brown-Conrady projection -> `T_cam_part` (and `T_base_part`).
5. Evaluate 25-point robot-relative pose error bounds (eps_t_V, eps_theta_V) and
   reverse-design optimal slot clearances via Theorem 2 + PG-3T Phi_funnel.

Runs in pure NumPy/SciPy (`.venv-win`) and optionally uses OpenCV (`PY10`).
No hardware calls.
"""
from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
import struct
from typing import Any

import numpy as np
from scipy import ndimage, optimize

try:
    import cv2  # type: ignore
    HAS_CV2 = True
except ImportError:  # pragma: no cover - exercised in .venv-win
    cv2 = None
    HAS_CV2 = False


@dataclass(frozen=True)
class CadTopModel:
    """2D top-face geometry extracted from a 3D CAD STL model (units: mm)."""

    height_mm: float
    origin_in_stl_mm: tuple[float, float, float]
    outer_vertices_mm: np.ndarray        # (K, 2) CCW outer loop around canonical origin
    inner_loops_mm: tuple[np.ndarray, ...]  # inner bore loops (CW or CCW)
    solid_centroid_mm: np.ndarray        # (2,) centroid of solid top face in canonical frame
    solid_area_mm2: float
    sample_points_mm: np.ndarray         # (N, 2) uniform contour samples
    sample_normals: np.ndarray           # (N, 2) unit contour normals
    radius_max_mm: float


def _polygon_signed_area_and_centroid(poly: np.ndarray) -> tuple[float, np.ndarray]:
    """Signed area (>0 for CCW) and centroid of a closed 2D polygon."""
    x = poly[:, 0]
    y = poly[:, 1]
    x_next = np.roll(x, -1)
    y_next = np.roll(y, -1)
    cross = x * y_next - x_next * y
    area = 0.5 * float(np.sum(cross))
    if abs(area) < 1e-12:
        return 0.0, np.mean(poly, axis=0)
    cx = float(np.sum((x + x_next) * cross)) / (6.0 * area)
    cy = float(np.sum((y + y_next) * cross)) / (6.0 * area)
    return area, np.array([cx, cy], dtype=np.float64)


def _read_stl_triangles(stl_path: str | Path) -> np.ndarray:
    """Read binary or ASCII STL into (T, 3, 3) float64 vertex coordinates."""
    path = Path(stl_path)
    raw = path.read_bytes()
    if len(raw) >= 84:
        n_tri = struct.unpack("<I", raw[80:84])[0]
        if len(raw) == 84 + 50 * n_tri and n_tri > 0:
            dt = np.dtype(
                [("n", "<f4", 3), ("v1", "<f4", 3), ("v2", "<f4", 3), ("v3", "<f4", 3), ("attr", "<u2")]
            )
            arr = np.frombuffer(raw[84:], dtype=dt)
            return np.stack([arr["v1"], arr["v2"], arr["v3"]], axis=1).astype(np.float64)
    # Fallback ASCII STL parser
    verts = []
    for line in raw.decode("ascii", errors="ignore").splitlines():
        s = line.strip()
        if s.startswith("vertex "):
            parts = s.split()
            verts.append([float(parts[1]), float(parts[2]), float(parts[3])])
    if len(verts) < 3 or len(verts) % 3 != 0:
        raise ValueError(f"failed to parse STL triangles from {path.name}")
    return np.asarray(verts, dtype=np.float64).reshape(-1, 3, 3)


def _chain_boundary_edges(edges: list[tuple[tuple[int, int], tuple[int, int]]], scale: float) -> list[np.ndarray]:
    """Chain undirected quantized 2D boundary edges into closed polygon loops."""
    adj: dict[tuple[int, int], list[tuple[int, int]]] = {}
    for a, b in edges:
        adj.setdefault(a, []).append(b)
        adj.setdefault(b, []).append(a)

    visited: set[tuple[tuple[int, int], tuple[int, int]]] = set()
    loops: list[np.ndarray] = []

    for start_a, start_b in edges:
        ekey = (start_a, start_b) if start_a < start_b else (start_b, start_a)
        if ekey in visited:
            continue
        loop = [start_a, start_b]
        visited.add(ekey)
        prev, curr = start_a, start_b
        while curr != start_a:
            nbrs = adj.get(curr, [])
            nxt = None
            for cand in nbrs:
                ckey = (curr, cand) if curr < cand else (cand, curr)
                if ckey not in visited:
                    nxt = cand
                    visited.add(ckey)
                    break
            if nxt is None:
                break
            if nxt != start_a:
                loop.append(nxt)
            prev, curr = curr, nxt
        if len(loop) >= 3:
            pts = np.asarray(loop, dtype=np.float64) / scale
            loops.append(pts)
    return loops


def _simplify_collinear(poly: np.ndarray, tol_rad: float = 1e-3) -> np.ndarray:
    """Remove redundant vertices lying on straight edges."""
    keep = []
    n = len(poly)
    for i in range(n):
        p_prev = poly[(i - 1) % n]
        p_curr = poly[i]
        p_next = poly[(i + 1) % n]
        v1 = p_curr - p_prev
        v2 = p_next - p_curr
        l1 = float(np.linalg.norm(v1))
        l2 = float(np.linalg.norm(v2))
        if l1 < 1e-9 or l2 < 1e-9:
            continue
        cos_a = float(np.clip(np.dot(v1, v2) / (l1 * l2), -1.0, 1.0))
        if np.arccos(cos_a) > tol_rad:
            keep.append(p_curr)
    return np.asarray(keep, dtype=np.float64) if len(keep) >= 3 else poly


def _sample_closed_loop(poly: np.ndarray, step_mm: float) -> tuple[np.ndarray, np.ndarray]:
    """Uniformly sample points and unit normals along a closed 2D loop."""
    pts_list = []
    nrm_list = []
    n = len(poly)
    for i in range(n):
        a = poly[i]
        b = poly[(i + 1) % n]
        edge = b - a
        length = float(np.linalg.norm(edge))
        if length < 1e-9:
            continue
        k = max(1, int(np.round(length / step_mm)))
        t = (np.arange(k, dtype=np.float64) + 0.5) / k
        seg_pts = a[None, :] + t[:, None] * edge[None, :]
        # Right-hand outward normal for CCW loop
        nrm = np.array([edge[1], -edge[0]], dtype=np.float64) / length
        pts_list.append(seg_pts)
        nrm_list.append(np.repeat(nrm[None, :], k, axis=0))
    return np.vstack(pts_list), np.vstack(nrm_list)


def extract_cad_top_contour(
    stl_path: str | Path,
    *,
    sample_step_mm: float = 0.5,
    z_tol_mm: float = 0.15,
) -> CadTopModel:
    """Extract top-face outer/inner contours and uniform oriented samples from STL."""
    if sample_step_mm <= 0 or not np.isfinite(sample_step_mm):
        raise ValueError("sample_step_mm must be positive")
    tris = _read_stl_triangles(stl_path)
    z_min = float(np.min(tris[:, :, 2]))
    z_max = float(np.max(tris[:, :, 2]))
    height = z_max - z_min
    if height <= 0:
        raise ValueError("degenerate STL height")

    # Select triangles lying completely on the top face (z ≈ z_max)
    top_mask = np.all(tris[:, :, 2] >= z_max - z_tol_mm, axis=1)
    top_tris = tris[top_mask]
    if len(top_tris) == 0:
        raise ValueError("no triangles found on top face")

    scale = 1000.0  # 1 micron quantization
    edge_counts: dict[tuple[tuple[int, int], tuple[int, int]], int] = {}
    for tri in top_tris:
        q = [(int(round(v[0] * scale)), int(round(v[1] * scale))) for v in tri]
        for a, b in ((q[0], q[1]), (q[1], q[2]), (q[2], q[0])):
            if a == b:
                continue
            key = (a, b) if a < b else (b, a)
            edge_counts[key] = edge_counts.get(key, 0) + 1

    boundary_edges = [e for e, c in edge_counts.items() if c == 1]
    loops = _chain_boundary_edges(boundary_edges, scale=scale)
    if not loops:
        raise ValueError("failed to extract closed top-face boundary loops")

    loop_info = []
    for lp in loops:
        area, centroid = _polygon_signed_area_and_centroid(lp)
        if area < 0:
            lp = lp[::-1].copy()
            area = -area
        loop_info.append((area, centroid, lp))

    loop_info.sort(key=lambda item: item[0], reverse=True)
    outer_area, outer_centroid, outer_raw = loop_info[0]
    inner_infos = loop_info[1:]

    # Canonical origin: inner bore center if present, else outer polygon centroid
    if inner_infos:
        origin_xy = inner_infos[0][1].copy()
    else:
        origin_xy = outer_centroid.copy()

    # Exact solid top-face area & centroid (outer minus inner holes)
    solid_area = outer_area - sum(a for a, _, _ in inner_infos)
    weighted_sum = outer_area * outer_centroid - sum(a * c for a, c, _ in inner_infos)
    solid_centroid_stl = weighted_sum / solid_area

    outer_centered = _simplify_collinear(outer_raw - origin_xy[None, :])
    inner_centered = tuple(lp - origin_xy[None, :] for _, _, lp in inner_infos)
    solid_centroid = solid_centroid_stl - origin_xy

    # Sample both outer and inner contours uniformly
    all_pts = []
    all_nrms = []
    p_out, n_out = _sample_closed_loop(outer_centered, sample_step_mm)
    all_pts.append(p_out)
    all_nrms.append(n_out)
    for lp in inner_centered:
        p_in, n_in = _sample_closed_loop(lp, sample_step_mm)
        all_pts.append(p_in)
        all_nrms.append(n_in)

    sample_pts = np.vstack(all_pts)
    sample_nrms = np.vstack(all_nrms)
    radius_max = float(np.max(np.linalg.norm(outer_centered, axis=1)))

    return CadTopModel(
        height_mm=height,
        origin_in_stl_mm=(float(origin_xy[0]), float(origin_xy[1]), float(z_max)),
        outer_vertices_mm=outer_centered,
        inner_loops_mm=inner_centered,
        solid_centroid_mm=solid_centroid,
        solid_area_mm2=float(solid_area),
        sample_points_mm=sample_pts,
        sample_normals=sample_nrms,
        radius_max_mm=radius_max,
    )


def project_points_pinhole(
    pts_cam_mm: np.ndarray,
    K: np.ndarray,
    dist_coeffs: np.ndarray | None = None,
) -> np.ndarray:
    """Project (N, 3) 3D camera points (mm) to (N, 2) pixels with Brown-Conrady distortion."""
    pts = np.asarray(pts_cam_mm, dtype=np.float64)
    z = np.maximum(pts[:, 2], 1e-6)
    x = pts[:, 0] / z
    y = pts[:, 1] / z

    if dist_coeffs is not None:
        d = np.asarray(dist_coeffs, dtype=np.float64).ravel()
        k1 = d[0] if len(d) > 0 else 0.0
        k2 = d[1] if len(d) > 1 else 0.0
        p1 = d[2] if len(d) > 2 else 0.0
        p2 = d[3] if len(d) > 3 else 0.0
        k3 = d[4] if len(d) > 4 else 0.0
        if k1 != 0.0 or k2 != 0.0 or p1 != 0.0 or p2 != 0.0 or k3 != 0.0:
            r2 = x * x + y * y
            radial = 1.0 + r2 * (k1 + r2 * (k2 + r2 * k3))
            x_d = x * radial + 2.0 * p1 * x * y + p2 * (r2 + 2.0 * x * x)
            y_d = y * radial + p1 * (r2 + 2.0 * y * y) + 2.0 * p2 * x * y
            x, y = x_d, y_d

    u = K[0, 0] * x + K[0, 2]
    v = K[1, 1] * y + K[1, 2]
    return np.column_stack([u, v])


def _fit_plane_ransac(
    pts_3d: np.ndarray,
    *,
    inlier_tol_mm: float = 4.0,
    n_iter: int = 120,
    seed: int = 0,
) -> tuple[np.ndarray, float]:
    """Deterministic RANSAC + SVD plane fit. Returns (n_up, d_table) with n_up[2] < 0."""
    n_pts = len(pts_3d)
    if n_pts < 20:
        raise ValueError("insufficient valid depth points for table plane fit")
    rng = np.random.default_rng(seed)
    best_count = -1
    best_n = np.array([0.0, 0.0, -1.0], dtype=np.float64)
    best_d = float(np.median(pts_3d[:, 2]))

    for _ in range(n_iter):
        idx = rng.choice(n_pts, size=3, replace=False)
        p0, p1, p2 = pts_3d[idx[0]], pts_3d[idx[1]], pts_3d[idx[2]]
        nrm = np.cross(p1 - p0, p2 - p0)
        norm_len = float(np.linalg.norm(nrm))
        if norm_len < 1e-6:
            continue
        nrm /= norm_len
        if nrm[2] > 0:
            nrm = -nrm
        d = -float(np.dot(nrm, p0))
        resid = np.abs(pts_3d @ nrm + d)
        count = int(np.count_nonzero(resid <= inlier_tol_mm))
        if count > best_count:
            best_count = count
            best_n, best_d = nrm, d

    # SVD refinement on inliers
    inliers = pts_3d[np.abs(pts_3d @ best_n + best_d) <= inlier_tol_mm]
    if len(inliers) >= 10:
        center = np.mean(inliers, axis=0)
        _, _, vt = np.linalg.svd(inliers - center, full_matrices=False)
        nrm = vt[-1]
        if nrm[2] > 0:
            nrm = -nrm
        d = -float(np.dot(nrm, center))
        return nrm, d
    return best_n, best_d


def _build_plane_frame(origin_cam_mm: np.ndarray, n_up: np.ndarray) -> np.ndarray:
    """Build right-handed T_cam_plane with z_axis = n_up (pointing toward camera)."""
    z_axis = np.asarray(n_up, dtype=np.float64)
    z_axis /= np.linalg.norm(z_axis)
    ref_x = np.array([1.0, 0.0, 0.0], dtype=np.float64)
    if abs(np.dot(ref_x, z_axis)) > 0.9:
        ref_x = np.array([0.0, 1.0, 0.0], dtype=np.float64)
    x_axis = ref_x - np.dot(ref_x, z_axis) * z_axis
    x_axis /= np.linalg.norm(x_axis)
    y_axis = np.cross(z_axis, x_axis)
    y_axis /= np.linalg.norm(y_axis)
    T = np.eye(4, dtype=np.float64)
    T[:3, 0] = x_axis
    T[:3, 1] = y_axis
    T[:3, 2] = z_axis
    T[:3, 3] = origin_cam_mm
    return T


def segment_top_face_from_depth(
    depth_mm: np.ndarray,
    K: np.ndarray,
    part_height_mm: float,
    *,
    expected_area_mm2: float | None = None,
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

    labels, n_comp = ndimage.label(cand_mask)
    if n_comp == 0:
        raise RuntimeError("no elevated top-face component found in depth map")

    # Select component closest to expected physical area (or largest if unspecified)
    best_lbl = None
    best_metric = np.inf if expected_area_mm2 is not None else -1.0
    for lbl in range(1, n_comp + 1):
        comp = (labels == lbl) & valid & (np.abs(h_map - part_height_mm) <= top_height_tol_mm)
        cnt = int(np.count_nonzero(comp))
        if cnt < 50:
            continue
        z_med = float(np.median(depth[comp]))
        area_est = cnt * (z_med / fx) * (z_med / fy)
        if expected_area_mm2 is not None:
            diff = abs(area_est - expected_area_mm2)
            if diff < best_metric:
                best_metric = diff
                best_lbl = lbl
        else:
            if area_est > best_metric:
                best_metric = area_est
                best_lbl = lbl

    if best_lbl is None:
        raise RuntimeError("No depth support for top component")
    footprint = labels == best_lbl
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

    ys, xs = np.where(top_mask)
    u0 = max(0, int(xs.min()) - roi_pad_px)
    v0 = max(0, int(ys.min()) - roi_pad_px)
    u1 = min(W, int(xs.max()) + 1 + roi_pad_px)
    v1 = min(H, int(ys.max()) + 1 + roi_pad_px)

    return {
        "T_cam_plane": T_cam_plane,
        "table_normal_up": n_up,
        "table_d_mm": float(d_table),
        "measured_height_mm": h_meas,
        "height_std_mm": h_std,
        "top_z_cam_mm": float(origin_top[2]),
        "top_pixel_count": int(np.count_nonzero(top_mask)),
        "roi_bbox_uv": (u0, v0, u1, v1),
        "top_mask": top_mask,
    }


def _nms_edges_pure(gray: np.ndarray, sigma: float = 1.2) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Pure NumPy/SciPy Gaussian-Sobel + Non-Maximum Suppression + hysteresis edges."""
    smooth = ndimage.gaussian_filter(gray.astype(np.float64), sigma=sigma)
    gx = ndimage.sobel(smooth, axis=1)
    gy = ndimage.sobel(smooth, axis=0)
    mag = np.hypot(gx, gy)
    mag_safe = np.maximum(mag, 1e-9)
    ux = gx / mag_safe
    uy = gy / mag_safe

    # 4-direction quantized gradient angle for vectorized NMS
    ang = (np.degrees(np.arctan2(gy, gx)) + 180.0) % 180.0
    m = mag
    nms = np.zeros_like(m)

    # Sector 0: 0 deg (horizontal gradient -> compare left/right)
    s0 = (ang < 22.5) | (ang >= 157.5)
    # Sector 1: 45 deg
    s1 = (ang >= 22.5) & (ang < 67.5)
    # Sector 2: 90 deg (vertical gradient -> compare up/down)
    s2 = (ang >= 67.5) & (ang < 112.5)
    # Sector 3: 135 deg
    s3 = (ang >= 112.5) & (ang < 157.5)

    p = np.pad(m, 1, mode="edge")
    c = p[1:-1, 1:-1]
    keep0 = s0 & (c >= p[1:-1, :-2]) & (c >= p[1:-1, 2:])
    keep1 = s1 & (c >= p[:-2, :-2]) & (c >= p[2:, 2:])
    keep2 = s2 & (c >= p[:-2, 1:-1]) & (c >= p[2:, 1:-1])
    keep3 = s3 & (c >= p[:-2, 2:]) & (c >= p[2:, :-2])
    nms[keep0 | keep1 | keep2 | keep3] = c[keep0 | keep1 | keep2 | keep3]

    nonzero = nms[nms > 0]
    if len(nonzero) < 20:
        return np.zeros(gray.shape, dtype=bool), ux, uy

    hi = max(float(np.percentile(nonzero, 88)), 12.0)
    lo = 0.45 * hi
    strong = nms >= hi
    weak = nms >= lo
    edges = ndimage.binary_propagation(strong, mask=weak, structure=np.ones((3, 3)))
    return edges, ux, uy


def compute_edge_fields(
    image: np.ndarray,
    roi_bbox_uv: tuple[int, int, int, int] | None = None,
    *,
    sigma: float = 1.2,
    use_cv2_canny: bool = False,
    canny_thresholds: tuple[int, int] | None = None,
) -> dict[str, Any]:
    """Compute edge mask, Euclidean distance transform, and nearest-edge gradient dirs."""
    img = np.asarray(image)
    if img.ndim == 3:
        # BGR/RGB luminance average
        gray_full = 0.299 * img[:, :, 2] + 0.587 * img[:, :, 1] + 0.114 * img[:, :, 0]
    elif img.ndim == 2:
        gray_full = img.astype(np.float64)
    else:
        raise ValueError("image must be 2D grayscale or 3D color")

    H, W = gray_full.shape
    if roi_bbox_uv is None:
        u0, v0, u1, v1 = 0, 0, W, H
    else:
        u0, v0, u1, v1 = roi_bbox_uv
    roi = gray_full[v0:v1, u0:u1]

    if use_cv2_canny and HAS_CV2:
        u8 = np.clip(roi, 0, 255).astype(np.uint8)
        blurred = cv2.GaussianBlur(u8, (0, 0), sigmaX=sigma)
        gx = cv2.Sobel(blurred, cv2.CV_64F, 1, 0, ksize=3)
        gy = cv2.Sobel(blurred, cv2.CV_64F, 0, 1, ksize=3)
        mag = np.hypot(gx, gy)
        ux = gx / np.maximum(mag, 1e-9)
        uy = gy / np.maximum(mag, 1e-9)
        med = float(np.median(blurred))
        lo = int(max(15, 0.5 * med))
        hi = int(min(240, max(50, 1.3 * med)))
        if canny_thresholds is not None:
            lo, hi = canny_thresholds
        edge_mask = cv2.Canny(blurred, lo, hi) > 0
        if canny_thresholds is None and np.count_nonzero(edge_mask) < 30:
            edge_mask = cv2.Canny(blurred, 20, 60) > 0
    else:
        edge_mask, ux, uy = _nms_edges_pure(roi, sigma=sigma)

    if int(np.count_nonzero(edge_mask)) < 10:
        raise RuntimeError("insufficient RGB edges inside ROI")

    dt_px, (ny_idx, nx_idx) = ndimage.distance_transform_edt(~edge_mask, return_indices=True)
    return {
        "roi_bbox_uv": (u0, v0, u1, v1),
        "edge_mask": edge_mask,
        "dt_px": dt_px.astype(np.float64),
        "nearest_ux": ux[ny_idx, nx_idx].astype(np.float64),
        "nearest_uy": uy[ny_idx, nx_idx].astype(np.float64),
    }


def register_part_25d(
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

    result: dict[str, Any] = {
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


def wrap_angle_deg(angle_deg: np.ndarray | float) -> np.ndarray | float:
    """Wrap angles in degrees to (-180, 180]."""
    wrapped = (np.asarray(angle_deg, dtype=np.float64) + 180.0) % 360.0 - 180.0
    if np.ndim(angle_deg) == 0:
        return float(wrapped)
    return wrapped


def evaluate_relative_motion_errors(
    est_base_xy_yaw: np.ndarray,
    robot_offsets_xy_yaw: np.ndarray,
    point_ids: np.ndarray | None = None,
) -> dict[str, Any]:
    """Evaluate vision error bounds (eps_t_V, eps_theta_V) against robot motion ground truth.

    For a stationary workpiece on the workbench observed from multiple robot poses,
    the ideal estimated base-frame pose `(x_base, y_base, yaw_base)` is constant.
    Deviations from the nominal origin estimate (or per-session median) equal the
    relative displacement error between camera estimation and Doosan encoder truth.
    """
    est = np.asarray(est_base_xy_yaw, dtype=np.float64)
    rob = np.asarray(robot_offsets_xy_yaw, dtype=np.float64)
    if est.ndim != 2 or est.shape[1] != 3 or rob.shape != est.shape or len(est) < 3:
        raise ValueError("est_base_xy_yaw and robot_offsets_xy_yaw must both be (N, 3) with N >= 3")
    if not np.isfinite(est).all() or not np.isfinite(rob).all():
        raise ValueError("non-finite values in error evaluation inputs")

    def _stats_from_xy_yaw(arr: np.ndarray, rob_arr: np.ndarray) -> dict[str, Any]:
        # Reference = circular mean for yaw, median for XY (or origin point 0)
        ref_xy = np.median(arr[:, :2], axis=0)
        rad = np.radians(arr[:, 2])
        ref_yaw = float(np.degrees(np.arctan2(np.mean(np.sin(rad)), np.mean(np.cos(rad)))))

        dxy = arr[:, :2] - ref_xy[None, :]
        dyaw = wrap_angle_deg(arr[:, 2] - ref_yaw)
        t_norm = np.linalg.norm(dxy, axis=1)
        y_abs = np.abs(dyaw)

        # Linear drift check vs robot commanded displacement magnitude
        rob_r = np.linalg.norm(rob_arr[:, :2], axis=1)
        if np.ptp(rob_r) > 1e-6 and np.std(t_norm) > 1e-9:
            slope, _ = np.polyfit(rob_r, t_norm, 1)
            corr = float(np.corrcoef(rob_r, t_norm)[0, 1])
        else:
            slope, corr = 0.0, 0.0

        return {
            "n": int(len(arr)),
            "bias_xy_mm": [float(np.mean(dxy[:, 0])), float(np.mean(dxy[:, 1]))],
            "bias_yaw_deg": float(np.mean(dyaw)),
            "trans_mm": {
                "p50": float(np.percentile(t_norm, 50)),
                "p95": float(np.percentile(t_norm, 95)),
                "p99": float(np.percentile(t_norm, 99)),
                "max": float(np.max(t_norm)),
                "rms": float(np.sqrt(np.mean(t_norm ** 2))),
            },
            "yaw_deg": {
                "p50": float(np.percentile(y_abs, 50)),
                "p95": float(np.percentile(y_abs, 95)),
                "p99": float(np.percentile(y_abs, 99)),
                "max": float(np.max(y_abs)),
                "rms": float(np.sqrt(np.mean(y_abs ** 2))),
            },
            "linear_drift_vs_motion": {
                "slope_mm_per_mm": float(slope),
                "corr_r": float(corr),
            },
        }

    out: dict[str, Any] = {"single_frame": _stats_from_xy_yaw(est, rob)}

    if point_ids is not None:
        pids = np.asarray(point_ids)
        if pids.shape != (len(est),):
            raise ValueError("point_ids length must match est_base_xy_yaw")
        uniq = np.unique(pids)
        agg_est = []
        agg_rob = []
        for pid in uniq:
            m = pids == pid
            xy_med = np.median(est[m, :2], axis=0)
            r_m = np.radians(est[m, 2])
            yaw_m = float(np.degrees(np.arctan2(np.median(np.sin(r_m)), np.median(np.cos(r_m)))))
            agg_est.append([xy_med[0], xy_med[1], yaw_m])
            agg_rob.append(np.median(rob[m], axis=0))
        out["multi_frame_median"] = _stats_from_xy_yaw(
            np.asarray(agg_est, dtype=np.float64),
            np.asarray(agg_rob, dtype=np.float64),
        )
    return out


# ---------------------------------------------------------------------------
# Theorem 2 & PG-3T slot clearance reverse-design (mirrors Sprint 1 S1-Final)
# ---------------------------------------------------------------------------

def _polygon_walls(poly_ccw: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Return outward unit normals (M, 2) and zero-clearance bounds (M,)."""
    edge = np.roll(poly_ccw, -1, axis=0) - poly_ccw
    n = np.column_stack([edge[:, 1], -edge[:, 0]])
    n /= np.linalg.norm(n, axis=1, keepdims=True)
    b0 = np.sum(n * poly_ccw, axis=1)
    return n, b0


def _clip_polygon_halfplanes(poly: np.ndarray, normals: np.ndarray, bounds: np.ndarray) -> np.ndarray:
    """Sutherland-Hodgman polygon clipping against n_i · x <= b_i."""
    pts = np.asarray(poly, dtype=np.float64)
    for n, b in zip(normals, bounds):
        if len(pts) < 3:
            return np.empty((0, 2), dtype=np.float64)
        vals = pts @ n - b
        nxt = np.roll(pts, -1, axis=0)
        vals_nxt = np.roll(vals, -1)
        out = []
        for p1, p2, v1, v2 in zip(pts, nxt, vals, vals_nxt):
            if v1 <= 1e-12:
                out.append(p1)
                if v2 > 1e-12:
                    t = v1 / (v1 - v2)
                    out.append(p1 + t * (p2 - p1))
            elif v2 <= 1e-12:
                t = v1 / (v1 - v2)
                out.append(p1 + t * (p2 - p1))
        pts = np.asarray(out, dtype=np.float64) if out else np.empty((0, 2), dtype=np.float64)
    return pts


def _disk_intersection_area(poly: np.ndarray, radius: float) -> float:
    """Exact area of intersection between CCW polygon and centered disk of radius."""
    if len(poly) < 3:
        return 0.0
    total = 0.0
    rr = radius * radius
    for a, b in zip(poly, np.roll(poly, -1, axis=0)):
        u = b - a
        aa = float(u @ u)
        if aa < 1e-24:
            continue
        h = float(a @ u)
        det = h * h - aa * (float(a @ a) - rr)
        ts = [0.0]
        if det > 0.0:
            sq = float(np.sqrt(det))
            for root in ((-h - sq) / aa, (-h + sq) / aa):
                if 0.0 < root < 1.0:
                    ts.append(root)
        ts.append(1.0)
        for t0, t1 in zip(ts, ts[1:]):
            x = a + t0 * u
            y = a + t1 * u
            cross = float(x[0] * y[1] - x[1] * y[0])
            mid = 0.5 * (x + y)
            total += cross if float(mid @ mid) < rr else rr * float(np.arctan2(cross, float(x @ y)))
    return abs(total) * 0.5


def _yaw_support_max(poly: np.ndarray, normals: np.ndarray, yaw_bound_rad: float) -> np.ndarray:
    """Exact worst-case support max_{theta in [-e, e], p in poly} n_i · R(theta) p."""
    # Support of vertex p along normal n as function of theta is ||p|| cos(theta + phi_p - phi_n).
    # Exact max on [-e, e] occurs at endpoints or critical point theta* = phi_n - phi_p.
    m = len(normals)
    res = np.full(m, -np.inf, dtype=np.float64)
    for i, n in enumerate(normals):
        phi_n = np.arctan2(n[1], n[0])
        for p in poly:
            r = float(np.hypot(p[0], p[1]))
            if r < 1e-12:
                res[i] = max(res[i], 0.0)
                continue
            phi_p = np.arctan2(p[1], p[0])
            cand = [-yaw_bound_rad, yaw_bound_rad]
            crit = ((phi_n - phi_p + np.pi) % (2.0 * np.pi)) - np.pi
            if -yaw_bound_rad <= crit <= yaw_bound_rad:
                cand.append(crit)
            for th in cand:
                val = r * np.cos(th + phi_p - phi_n)
                if val > res[i]:
                    res[i] = val
    return res


def _chebyshev_inradius(normals: np.ndarray, bounds: np.ndarray) -> float:
    """Inradius of convex polygon {x : n_i · x <= b_i} via 3-var LP (-inf if empty)."""
    # maximize r  s.t.  n_i · x + r <= b_i  (since ||n_i|| = 1)
    c = np.array([0.0, 0.0, -1.0], dtype=np.float64)
    A_ub = np.column_stack([normals, np.ones(len(normals), dtype=np.float64)])
    res = optimize.linprog(c, A_ub=A_ub, b_ub=bounds, bounds=[(None, None), (None, None), (None, None)], method="highs")
    if not res.success:
        return -np.inf
    return float(res.x[2])


def _rigid_yaw_ceiling_deg(poly: np.ndarray, normals: np.ndarray, b0: np.ndarray, clearance_eff: float) -> float:
    """Binary search exact rigid yaw ceiling eps_theta*(c) in degrees."""
    if clearance_eff <= 0:
        return 0.0
    lo, hi = 0.0, np.radians(45.0)
    for _ in range(40):
        mid = 0.5 * (lo + hi)
        b_eff = b0 + clearance_eff - _yaw_support_max(poly, normals, mid)
        if _chebyshev_inradius(normals, b_eff) >= 0.0:
            lo = mid
        else:
            hi = mid
    return float(np.degrees(lo))


def recommend_slot_clearances(
    eps_t_mm: float,
    eps_theta_deg: float,
    cad_outer_ccw_mm: np.ndarray,
    *,
    clearances_mm: tuple[float, ...] = (0.4, 0.6, 0.8, 1.0, 1.2, 1.6, 2.0, 2.5, 3.0),
    bevel_mm: float = 1.0,
    tilt_loss_mm: float = 0.087,  # Lemma 1: L_eng=20mm, eps_psi=0.5 deg -> ~0.087 mm
) -> list[dict[str, Any]]:
    """Map measured (eps_t_V, eps_theta_V) onto Theorem 2 & PG-3T across slot clearances.

    Follows theory_framework.md V1.5:
    - r_cap = min(0.5, bevel_mm / 2)
    - Phase II (Tier 1) certified iff Q_cap != empty and eps_t_mm <= r_cap + rho_in(Q_cap)
    - Otherwise Phi_funnel >= 0.50 -> Tier 2 (1-probe M4), else Tier 3 (multi-probe).
    """
    if eps_t_mm <= 0 or eps_theta_deg < 0 or bevel_mm < 0:
        raise ValueError("invalid uncertainty or bevel parameters")
    poly = np.asarray(cad_outer_ccw_mm, dtype=np.float64)
    area, _ = _polygon_signed_area_and_centroid(poly)
    if area < 0:
        poly = poly[::-1].copy()
    normals, b0 = _polygon_walls(poly)
    r_cap = min(0.5, 0.5 * bevel_mm)
    yaw_rad = np.radians(eps_theta_deg)

    # Outer bounding box for clipping the chamfer funnel polygon
    R_box = max(eps_t_mm * 2.0, 20.0)
    box = np.array([[-R_box, -R_box], [R_box, -R_box], [R_box, R_box], [-R_box, R_box]], dtype=np.float64)

    rows = []
    for c in clearances_mm:
        c_eff = float(c) - float(tilt_loss_mm)
        yaw_ceil = _rigid_yaw_ceiling_deg(poly, normals, b0, c_eff)

        # Theorem 2 Phase II check (worst-case yaw intersection Q_cap)
        b_q = b0 + c_eff - _yaw_support_max(poly, normals, yaw_rad)
        rho_in = _chebyshev_inradius(normals, b_q)
        rigid_feasible = bool(rho_in >= 0.0)
        eps_t_suff = float(r_cap + rho_in) if rigid_feasible else -np.inf
        phase_ii = bool(rigid_feasible and (eps_t_mm <= eps_t_suff + 1e-9))

        # Centered chamfer funnel coverage Phi_funnel via Gauss-Legendre quadrature
        def _frac(th: float) -> float:
            ct, st = np.cos(th), np.sin(th)
            R = np.array([[ct, -st], [st, ct]], dtype=np.float64)
            supp = np.max((poly @ R.T) @ normals.T, axis=0)
            b_fun = b0 + c + bevel_mm - supp
            q_poly = _clip_polygon_halfplanes(box, normals, b_fun)
            if len(q_poly) < 3:
                return 0.0
            return _disk_intersection_area(q_poly, eps_t_mm) / (np.pi * eps_t_mm * eps_t_mm)

        if yaw_rad == 0.0:
            phi = _frac(0.0)
        else:
            m_seg = max(1, int(np.ceil(eps_theta_deg / 0.25)))
            dx = yaw_rad / m_seg
            gl_x, gl_w = np.polynomial.legendre.leggauss(4)
            phi = sum(
                float(w) * _frac((j + 0.5 + 0.5 * float(x)) * dx)
                for j in range(-m_seg, m_seg)
                for x, w in zip(gl_x, gl_w)
            ) / (4.0 * m_seg)
        phi = float(np.clip(phi, 0.0, 1.0))

        tier = 1 if phase_ii else (2 if phi >= 0.50 else 3)
        rows.append(
            {
                "clearance_mm": float(c),
                "bevel_mm": float(bevel_mm),
                "rigid_yaw_ceiling_deg": yaw_ceil,
                "rigid_inradius_mm": float(rho_in) if rigid_feasible else None,
                "eps_t_suff_mm": eps_t_suff if rigid_feasible else None,
                "phase": "Phase_II" if phase_ii else "Phase_V",
                "phi_funnel": phi,
                "pg3t_tier": tier,
            }
        )
    return rows
