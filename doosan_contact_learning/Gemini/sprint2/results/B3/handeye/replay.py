"""Compare saved cam-to-end estimates on local chessboard images. No device I/O."""
import csv
import json
import sys
from pathlib import Path

import cv2
import numpy as np
from scipy.spatial.transform import Rotation
from self_calibration import candidates, comparison, verify

HERE = Path(__file__).resolve().parent


def legacy(folder):
    cfg = json.loads((HERE / "calibration.json").read_text())
    cfg["intrinsics"] = {key: cfg["intrinsics"][key] for key in ("1", "2")}
    cfg["T_cam2end"] = {k: v for k, v in cfg["T_cam2end"].items() if "_self_" not in k}
    with (HERE / "index_map.csv").open() as f:
        rows = list(csv.DictReader(f))
    keep = [int(r["original_num"]) for r in rows if r["status"] == "kept"]
    assert len(keep) == 24 and len(set(keep)) == 24
    records = json.loads((folder / "record.json").read_text())
    assert [r["num"] for r in records] == list(range(30))
    points = np.zeros((88, 3))
    points[:, :2] = np.mgrid[:11, :8].T.reshape(-1, 2) * 20
    base = np.tile(np.eye(4), (30, 1, 1))
    camera = {k: base.copy() for k in cfg["intrinsics"]}
    for i, row in enumerate(records):
        pose = row["robot"]
        base[i, :3, 3] = pose[:3]
        base[i, :3, :3] = Rotation.from_euler("ZYZ", pose[3:6], degrees=True).as_matrix()
        img = cv2.imread(str(folder / f"{i:06d}.jpg"))
        assert img is not None and img.shape[:2] == (720, 1280), i
        flags = cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE | cv2.CALIB_CB_FAST_CHECK
        ok, c = cv2.findChessboardCorners(img, (11, 8), flags=flags)
        assert ok, i
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        c = cv2.cornerSubPix(gray, c, (11, 11), (-1, -1), (3, 30, 0.1))
        for key, intr in cfg["intrinsics"].items():
            ok, r, t = cv2.solvePnP(points, c.astype(float), np.array(intr["K"]), np.array(intr["D"], float))
            assert ok, i
            camera[key][i, :3, :3] = cv2.Rodrigues(r)[0]
            camera[key][i, :3, 3] = t.ravel()
    for name, matrix in cfg["T_cam2end"].items():
        x = np.array(matrix)
        np.testing.assert_allclose(x[3], [0, 0, 0, 1])
        np.testing.assert_allclose(x[:3, :3].T @ x[:3, :3], np.eye(3), atol=1e-7)
        assert np.linalg.det(x[:3, :3]) > 0
        transform = base @ x @ camera[name[-1]]
        xyz = points @ transform[:, :3, :3].transpose(0, 2, 1) + transform[:, None, :3, 3]
        for sample in (xyz, xyz[keep]):
            delta = sample - sample.mean(axis=0)
            rms = [np.sqrt(np.mean(np.sum(delta[:, :, :n] ** 2, axis=2))) for n in (3, 2)]
            yield [name, len(sample), *[f"{val:.6f}" for val in rms]]


def replay(folder, legacy_only=False):
    yield from legacy(folder)
    if legacy_only:
        return
    cfg = json.loads((HERE / "calibration.json").read_text())
    report, base, cameras = verify(folder, cfg)
    _, matrices = candidates(report)
    with (HERE / "index_map.csv").open() as f:
        keep = [int(r["original_num"]) for r in csv.DictReader(f) if r["status"] == "kept"]
    yield from comparison(base, cameras, matrices, keep)


if __name__ == "__main__":
    import argparse
    parser = argparse.ArgumentParser()
    parser.add_argument("folder", type=Path)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--legacy-only", action="store_true")
    mode.add_argument("--verify", action="store_true", help="Emit fresh two-track metrics as JSON")
    args = parser.parse_args()
    if args.verify:
        cfg = json.loads((HERE / "calibration.json").read_text())
        print(json.dumps(verify(args.folder, cfg)[0], indent=2, allow_nan=False))
        sys.exit(0)
    writer = csv.writer(sys.stdout)
    writer.writerow(["candidate", "frames", "xyz_rms_mm", "xy_rms_mm"])
    writer.writerows(replay(args.folder, args.legacy_only))
