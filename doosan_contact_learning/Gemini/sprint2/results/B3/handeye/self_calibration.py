"""B3.1b offline calibration. No controller, camera SDK or motion dependencies."""
from itertools import combinations
import json

import numpy as np
from scipy.spatial.transform import Rotation

ALL = np.arange(30)
TEST = ALL[3::4]
TRAIN = np.setdiff1d(ALL, TEST)
METHODS = ("tsai", "park", "horaud", "andreff", "daniilidis")
BOARD = np.zeros((88, 3), np.float32)
BOARD[:, :2] = np.mgrid[:11, :8].T.reshape(-1, 2) * 20


def detect(folder):
    import cv2 as cv
    records = json.loads((folder / "record.json").read_text())
    if [r["num"] for r in records] != ALL.tolist():
        raise ValueError("Expected original records 0..29 in order")
    base = np.tile(np.eye(4), (30, 1, 1))
    corners = []
    for i, row in enumerate(records):
        pose = row["robot"]
        base[i, :3, 3] = pose[:3]
        base[i, :3, :3] = Rotation.from_euler("ZYZ", pose[3:6], degrees=True).as_matrix()
        img = cv.imread(str(folder / f"{i:06d}.jpg"))
        if img is None or img.shape != (720, 1280, 3):
            raise ValueError(f"Missing or invalid frame {i}")
        ok, pts = cv.findChessboardCornersSB(cv.cvtColor(img, cv.COLOR_BGR2GRAY), (11, 8),
                                            flags=cv.CALIB_CB_EXHAUSTIVE | cv.CALIB_CB_ACCURACY)
        if not ok or pts.shape != (88, 1, 2):
            raise ValueError(f"SB failure at frame {i}")
        corners.append(pts)
    return base, np.array(corners)


def stats(values):
    v = np.asarray(values)
    return dict(rms=float(np.sqrt(np.mean(v**2))), p95=float(np.percentile(v, 95)), max=float(v.max()))


def distance(a, b):
    angle = Rotation.from_matrix(a[:3, :3].T @ b[:3, :3]).magnitude()
    return [float(np.linalg.norm(a[:3, 3] - b[:3, 3])), float(np.degrees(angle))]


def residual(pairs):
    mm, deg = np.array([distance(a, b) for a, b in pairs]).T
    return dict(pairs=len(mm), translation_mm=stats(mm), rotation_deg=stats(deg))


def xyz(base, x, camera):
    t = base @ x @ camera
    return BOARD @ t[:, :3, :3].transpose(0, 2, 1) + t[:, None, :3, 3]


def consistency(delta):
    return dict(xyz_mm=stats(np.linalg.norm(delta, axis=-1)),
                xy_mm=stats(np.linalg.norm(delta[..., :2], axis=-1)),
                axis_rms_mm=np.sqrt(np.mean(delta**2, axis=(0, 1))).tolist())


def metrics(base, x, camera, fit, sample):
    q = xyz(base, x, camera)
    z = q[sample, :, 2].mean(axis=1)
    depth = (BOARD.mean(axis=0) @ camera[sample, :3, :3].transpose(0, 2, 1)
             + camera[sample, :3, 3])[:, 2]
    pairs = [(np.linalg.inv(base[i]) @ base[j] @ x,
              x @ camera[i] @ np.linalg.inv(camera[j])) for i, j in combinations(sample, 2)]
    return dict(vs_fit=consistency(q[sample] - q[fit].mean(axis=0)),
                within_sample=consistency(q[sample] - q[sample].mean(axis=0)),
                ax_xb=residual(pairs),
                center_z_slope_mm_per_mm=float(np.polyfit(depth, z, 1)[0]),
                origin_z_slope_mm_per_mm=float(np.polyfit(camera[sample, 2, 3], q[sample, 0, 2], 1)[0]))


def pnp(corners, k, d):
    import cv2 as cv
    camera = np.tile(np.eye(4), (len(corners), 1, 1))
    errors = []
    for i, pts in enumerate(corners):
        ok, r, t = cv.solvePnP(BOARD, pts, k, d, flags=cv.SOLVEPNP_IPPE)
        if not ok:
            raise ValueError(f"IPPE failure at {i}")
        r, t = cv.solvePnPRefineLM(BOARD, pts, k, d, r, t)
        camera[i, :3, :3] = cv.Rodrigues(r)[0]
        camera[i, :3, 3] = t.ravel()
        uv = cv.projectPoints(BOARD.astype(float), r, t, k, d)[0]
        errors.append(np.linalg.norm((uv - pts).reshape(-1, 2), axis=1))
    return camera, np.array(errors)


def solve(base, camera):
    import cv2 as cv
    solutions = {}
    for method in METHODS:
        x = np.eye(4)
        r, t = cv.calibrateHandEye(base[:, :3, :3], base[:, :3, 3], camera[:, :3, :3],
                                   camera[:, :3, 3], method=getattr(cv, "CALIB_HAND_EYE_" + method.upper()))
        x[:3, :3], x[:3, 3] = r, t.ravel()
        if not np.isfinite(x).all() or abs(np.linalg.det(r) - 1) > 1e-6:
            raise ValueError(method)
        solutions[method] = x
    return solutions


def track(base, corners, fit, sample):
    import cv2 as cv
    rms, k, d, _, _ = cv.calibrateCamera([BOARD] * len(fit), list(corners[fit]), (1280, 720), None, None)
    camera, err = pnp(corners, k, d)
    solutions = solve(base[fit], camera[fit])
    report = dict(fit=fit.tolist(), evaluation=sample.tolist(), K=k.tolist(), D=d.ravel().tolist(),
                  calibration_rms_px=rms, reprojection_px=stats(err[sample]),
                  disagreement=residual(combinations(solutions.values(), 2)),
                  solvers={m: dict(T_cam2end=x.tolist(), **metrics(base, x, camera, fit, sample))
                           for m, x in solutions.items()})
    return report, solutions, camera


def verify(folder, cfg):
    import cv2 as cv
    base, corners = detect(folder)
    train, a, ca = track(base, corners, TRAIN, TEST)
    full, b, cb = track(base, corners, ALL, ALL)
    shift = {m: dict(zip(("mm", "deg"), distance(a[m], b[m]))) for m in METHODS}
    report = dict(opencv=cv.__version__, heldout_stride=4, train23=train, all30=full,
                  all30_vs_train23=shift, tcp_zero_verified=False)
    report["legacy_controls"] = {}
    for key in ("1", "2"):
        intr = cfg["intrinsics"][key]
        cam, err = pnp(corners, np.array(intr["K"]), np.array(intr["D"], float))
        old = solve(base, cam)
        report["legacy_controls"][key] = dict(
            all30_reprojection_px=stats(err),
            disagreement=residual(combinations(old.values(), 2)),
            horaud=metrics(base, old["horaud"], cam, ALL, ALL))
    return report, base, {"train23": ca, "all30": cb}


def candidates(report):
    intrinsics, matrices = {}, {}
    for key in ("train23", "all30"):
        tr = report[key]
        intrinsics["3_self_" + key] = {k: tr[k] for k in ("K", "D")}
        for method in METHODS:
            matrices[key + "_self_" + method] = tr["solvers"][method]["T_cam2end"]
    return intrinsics, matrices


def comparison(base, cameras, matrices, keep):
    for name, matrix in matrices.items():
        q = xyz(base, np.array(matrix), cameras[name.split("_")[0]])
        for subset in (ALL, keep, TEST):
            sample = q[subset]
            result = consistency(sample - sample.mean(axis=0))
            yield [name, len(sample), *(f"{result[k]['rms']:.6f}" for k in ("xyz_mm", "xy_mm"))]
