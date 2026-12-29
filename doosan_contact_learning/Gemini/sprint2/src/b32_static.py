"""Offline B3.2 replay. Writes review candidates locally, never captures or publishes."""
from itertools import combinations
import hashlib
import json
from pathlib import Path
import time

import numpy as np

import b3_cad25d_reg as reg
from b3_capture_win import (ROOT, SAMPLES, ZERO_MM, ZERO_DEG, calibration, difference,
                            require, transform)

HERE = Path(__file__).resolve().parent
ARCHIVE = HERE.parent / "results/B3/b32_static"
MODEL = ROOT / "model/model1.stl"
SETTINGS = dict(sample_step_mm=0.5, use_cv2_canny=True, edge_sigma=0.8, canny_thresholds=[20, 60],
                orient_weight=2.0, coarse_yaw_step_deg=5.0, roi_pad_px=55, local_radius_mm=80.0)


def digest(path):
    return hashlib.sha256(path.read_bytes().replace(b"\r\n", b"\n") if path.suffix == ".py"
                          else path.read_bytes()).hexdigest()


def manifest():
    return dict(settings=SETTINGS, intrinsics="3_self_all30", extrinsics="all30_self_horaud",
                calibration=calibration(), depth_frame="raw_color_aligned_z16",
                resolution=[1280, 720], fps=30, imu=False, model_sha256=digest(MODEL),
                algorithm_sha256=digest(Path(reg.__file__)), replay_sha256=digest(Path(__file__)),
                opencv=reg.cv2.__version__ if reg.HAS_CV2 else None)


def check_tcp(metas):
    records, poses, joints = [], [], []
    for meta in metas:
        require(meta["calibration"] == calibration(), "Wrong calibration")
        require(meta["resolution"] == [1280, 720] and meta["fps"] == 30 and
                meta["aligned_to"] == "raw_color" and meta["imu"] is False, "Wrong streams")
        color, depth = meta["color"], meta["depth"]
        skew = abs(color["timestamp_ms"] - depth["timestamp_ms"])
        require(color["domain"] == depth["domain"] and skew <= 1000/60, "Unsynchronized frames")
        r = meta["robot"]
        flange = transform(r["flange"])
        delta = np.linalg.inv(flange) @ transform(r["posx"])
        mm, deg = difference(delta)
        stamps = np.array(r["bracket_ms"])
        require(r["tcp_zero_verified"] and mm <= ZERO_MM and deg <= ZERO_DEG and
                r["max_tcp_mm"] <= ZERO_MM and r["max_tcp_deg"] <= ZERO_DEG, "Nonzero TCP")
        require(len(stamps) == r["packets"] >= 3 and stamps[0] < 0 < stamps[-1] and
                np.all((np.diff(stamps) > 0) & (np.diff(stamps) < 250)), "No time bracket")
        records.append(dict(packets=r["packets"], nearest_host_ms=r["nearest_ms"],
                            frameset_skew_ms=skew, max_tcp_mm=r["max_tcp_mm"],
                            max_tcp_deg=r["max_tcp_deg"]))
        poses.append(flange)
        joints.append(r["posj"])
    require(len(records) == 3, "Three samples required")
    motion = np.max([difference(np.linalg.inv(a) @ b) for a, b in combinations(poses, 2)], axis=0)
    joint_range = float(np.ptp(joints, axis=0).max())
    require(motion[0] <= .25 and motion[1] <= .05 and joint_range <= .05, "Pose changed")
    return dict(scope="B3.2 sampled feedback only", tcp_zero_verified=True, tolerance_mm=ZERO_MM,
                tolerance_deg=ZERO_DEG, samples=records, max_flange_delta_mm=float(motion[0]),
                max_flange_delta_deg=float(motion[1]), max_joint_range_deg=joint_range)


def project_loop(loop, pose, k, d):
    # Densify even straight CAD edges before applying nonlinear forward projection.
    points, _ = reg._sample_closed_loop(loop, 0.20)
    uv = reg.project_points_pinhole(points @ pose[:3, :2].T + pose[:3, 3], k, d)
    return np.rint(uv).astype(np.int32)


def evaluate(img, raw, meta, cad):
    import cv2
    require(img is not None and img.shape == (720, 1280, 3) and raw.shape == img.shape[:2]
            and raw.dtype == np.uint16 and 0 < meta["depth_scale"] < .1, "Bad RGB-D sample")
    calib = calibration()
    k, d = np.array(calib["K"]), np.array(calib["D"])
    base_cam = transform(meta["robot"]["flange"]) @ np.array(calib["cam2end"])
    options = {key: value for key, value in SETTINGS.items() if key != "sample_step_mm"}
    start = time.perf_counter()
    result = reg.register_part_25d(img, raw * (1000 * meta["depth_scale"]), cad, k, d,
                                   T_base_cam=base_cam, return_support=True, **options)
    elapsed = time.perf_counter() - start
    outer, inner = [project_loop(loop, result["T_cam_part"], k, d)
                    for loop in (cad.outer_vertices_mm, *cad.inner_loops_mm)]
    x, y, w, h = cv2.boundingRect(outer)
    require(x >= 16 and y >= 16 and x+w+16 <= 1280 and y+h+16 <= 720, "Clipped part")
    mask = np.zeros(raw.shape, np.uint8)
    cv2.fillPoly(mask, [outer], 1)
    cv2.fillPoly(mask, [inner], 0)
    area = int(mask.sum())
    holes = int(np.count_nonzero((mask != 0) & (raw == 0)))
    metrics = {name: result[name] for name in (
        "measured_height_mm", "height_std_mm", "top_pixel_count", "top_z_cam_mm",
        "table_d_mm", "inlier_ratio_2px", "median_edge_dist_px", "p95_edge_dist_px")}
    metrics.update(registration_ms=elapsed*1000, solid_mask_px=area, invalid_depth_px=holes,
                   solid_valid_depth_px=area-holes,
                   solid_top_inliers_px=int(np.count_nonzero(result["top_mask"] & (mask != 0))),
                   hole_fraction=holes/area, yaw_plane_deg=result["pose_plane"]["theta_deg"],
                   yaw_base_deg=result["pose_base"]["yaw_deg"],
                   table_axis_depth_mm=result["table_d_mm"] / -result["table_normal_up"][2])
    metrics["height_error_mm"] = abs(metrics["measured_height_mm"] - 40.0)
    metrics["meets_targets"] = bool(metrics["height_error_mm"] <= 3 and
                                    metrics["height_std_mm"] <= 2 and metrics["inlier_ratio_2px"] >= .8)
    # Only the immediate part neighborhood is eligible for manual review and export.
    view = img.copy()
    for loop, color in [(outer, (0, 208, 255)), (inner, (255, 235, 65))]:
        cv2.polylines(view, [loop], True, color, 1, cv2.LINE_AA)
    return metrics, view[y-16:y+h+16, x-16:x+w+16], result["T_base_part"]


def save(path, obj):
    path.write_bytes((json.dumps(obj, allow_nan=False, indent=2) + "\n").encode())


def main():
    import cv2
    frozen = ARCHIVE / "frozen.json"
    spec = manifest()
    if frozen.exists():
        require(json.loads(frozen.read_text()) == spec, "Frozen registration inputs changed")
    cad = reg.extract_cad_top_contour(MODEL, sample_step_mm=SETTINGS["sample_step_mm"])
    require(len(cad.outer_vertices_mm) == 6 and len(cad.inner_loops_mm) == 1 and
            np.allclose(np.ptp(cad.outer_vertices_mm, axis=0), [62, 86], atol=.05) and
            np.allclose(np.ptp(cad.inner_loops_mm[0], axis=0), 50, atol=.05) and
            abs(cad.height_mm-40) < .05, "Wrong CAD")
    folders = [SAMPLES / slot for slot in ("01", "02", "03")]
    metas = [json.loads((p / "metadata.json").read_text()) for p in folders]
    tcp = check_tcp(metas)
    out = SAMPLES.parent / "b32_review"
    out.mkdir(exist_ok=True)
    rows = []
    for p, meta in zip(folders, metas):
        row, view, pose = evaluate(cv2.imread(str(p/"color.png")),
                                   np.load(p/"depth.npy", allow_pickle=False), meta, cad)
        require(cv2.imwrite(str(out / f"overlay_{p.name}.png"), view), "Write failed")
        np.save(p / "base_part.npy", pose, allow_pickle=False)
        rows.append(dict(sample=p.name, **row))
    save(out / "b32_metrics.json", dict(samples=rows, all_meet_targets=all(r["meets_targets"] for r in rows)))
    save(out / "tcp_check.json", tcp)
    save(out / "frozen.json", spec)
    print("Local replay complete. Review cropped overlays before publication.")


if __name__ == "__main__":
    main()
