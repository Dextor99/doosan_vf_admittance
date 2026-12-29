"""B3.2b read-only replay and metric-space boundary diagnostics."""
from pathlib import Path
import json
import numpy as np
from scipy.spatial import cKDTree

import b32_static as v1
import b3_cad25d_reg as reg
from b3_capture_win import calibration, SAMPLES, require

LOCAL = SAMPLES.parent / "b32b"
PUBLIC = v1.ARCHIVE.parent / "b32b_verify"
HISTORY = {"A": "", "B": "white_paper", "C": "background_03", "D": "height_380"}
CAD = reg.extract_cad_top_contour(v1.MODEL, sample_step_mm=0.5)
INTR = calibration()
K, D = np.array(INTR["K"]), np.array(INTR["D"])
OPTIONS = {k: v for k, v in v1.SETTINGS.items() if k != "sample_step_mm"}


def plane_points(uv, pose):
    """Ray through raw pixel -> intersection with CAD plane -> local metric XY."""
    import cv2
    xy = cv2.undistortPointsIter(np.asarray(uv, float).reshape(-1, 1, 2), K, D, None, None,
                                (3, 30, 1e-12)).reshape(-1, 2)
    rays = np.column_stack((xy, np.ones(len(xy))))
    n, o = pose[:3, 2], pose[:3, 3]
    scale = (o @ n) / (rays @ n)
    require(np.all(scale > 0), "Invalid intersection")
    return (rays * scale[:, None] - o) @ pose[:3, :2]


def regions():
    outer = CAD.outer_vertices_mm
    edges = np.roll(outer, -1, axis=0) - outer
    counts = np.maximum(1, np.rint(np.linalg.norm(edges, axis=1)/.5).astype(int))
    labels = np.repeat(np.arange(6), counts)
    idx = np.arange(len(CAD.sample_points_mm))
    masks = dict(all=idx >= 0, outer=idx < len(labels), hole=idx >= len(labels))
    masks["chamfer"] = np.zeros(len(idx), bool)
    for j, e in enumerate(edges):
        mask = masks[f"edge{j+1}"] = np.zeros(len(idx), bool)
        mask[:len(labels)] = labels == j
        if np.isclose(abs(e[0]), abs(e[1]), atol=.01):
            masks["chamfer"] |= mask
    return masks


def diagnostics(img, result):
    pose = result["T_cam_part"]
    roi = result["roi_bbox_uv"]
    fields = reg.compute_edge_fields(img, roi, sigma=OPTIONS["edge_sigma"],
                                     canny_thresholds=OPTIONS["canny_thresholds"], use_cv2_canny=True)
    observed = plane_points(np.argwhere(fields["edge_mask"])[:, ::-1] + np.array(roi[:2]), pose)
    points = CAD.sample_points_mm
    distances, nearest = cKDTree(observed).query(points)
    # Both loops are CCW. Positive means outward from the enclosed polygon/circle.
    signed = np.sum((observed[nearest] - points) * CAD.sample_normals, axis=1)
    report = {}
    for name, mask in regions().items():
        d, s = distances[mask], signed[mask]
        report[name] = dict(n=len(d), r050=float(np.mean(d <= .5)), r075=float(np.mean(d <= .75)),
                            r100=float(np.mean(d <= 1)), median=float(np.median(d)),
                            p95=float(np.percentile(d, 95)), maximum=float(d.max()),
                            signed_median=float(np.median(s)), signed_mean=float(s.mean()))
    return report


def read(folder):
    import cv2
    meta = json.loads((folder/"metadata.json").read_text())
    require(meta["calibration"] == INTR and meta["robot"]["tcp_zero_verified"], "Invalid baseline")
    img = cv2.imread(str(folder/"color.png"))
    z = np.load(folder/"depth.npy", allow_pickle=False)
    require(img.shape == (720,1280,3) and z.shape == img.shape[:2] and z.dtype == np.uint16, "Bad frame")
    return img, z*(1000*meta["depth_scale"])


def history():
    for tag, folder in HISTORY.items():
        root = SAMPLES.parent / folder
        review = root/"b32_review"
        require(json.loads((review/"frozen.json").read_text()) == v1.manifest(), "V1 changed")
        for row in json.loads((review/"b32_metrics.json").read_text())["samples"]:
            yield tag+row["sample"], root/"b32_samples"/row["sample"], row


def summary(img, r):
    return dict(regions=diagnostics(img, r), height=r["measured_height_mm"], sd=r["height_std_mm"],
                px2=r["inlier_ratio_2px"], yaw=r["pose_plane"]["theta_deg"])


if __name__ == "__main__":
    LOCAL.mkdir(exist_ok=True, parents=True)
    rows = {}
    for key, folder, old in history():
        img, z = read(folder)
        r = reg.register_part_25d(img, z, CAD, K, D, **OPTIONS)
        for field in ("inlier_ratio_2px", "measured_height_mm", "height_std_mm", "median_edge_dist_px"):
            require(abs(r[field]-old[field]) < 1e-6, "V1 replay mismatch")
        rows[key] = dict(**summary(img, r), original_pass=old["meets_targets"],
                         pose=r["T_cam_part"].tolist())
        print(key, *[round(rows[key]["regions"][k]["r075"], 3) for k in ("all","outer","chamfer","hole")])
    v1.save(LOCAL/"v1.json", rows)
