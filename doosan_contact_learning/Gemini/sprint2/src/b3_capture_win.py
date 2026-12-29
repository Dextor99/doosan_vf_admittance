"""Single stationary D435i frameset plus passive B2 feedback. One process per pose."""
import argparse
import ctypes as ct
from datetime import datetime, timezone
import hashlib
import ipaddress
import json
import os
from pathlib import Path
import time

import numpy as np
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[3]
LOCAL = ROOT / "outputs/gemini_sprint2"
SAMPLES = LOCAL / "B3/b32_samples"
CAL = Path(__file__).resolve().parents[1] / "results/B3/handeye/calibration.json"
DLL_SHA = "34c8b1a6ef7e7c538c91f8e15c1b9c8b13821ae47ad29da26ab5cc8138665c51"
ZERO_MM, ZERO_DEG = 0.1, 0.05


def require(ok, msg):
    if not ok:
        raise ValueError(msg)


def calibration():
    cfg = json.loads(CAL.read_text())
    intr = cfg["intrinsics"]["3_self_all30"]
    return dict(K=intr["K"], D=intr["D"], cam2end=cfg["T_cam2end"]["all30_self_horaud"])


def transform(pose):
    t = np.eye(4)
    t[:3, 3] = pose[:3]
    t[:3, :3] = Rotation.from_euler("ZYZ", pose[3:], degrees=True).as_matrix()
    return t


def difference(t):
    return [float(np.linalg.norm(t[:3, 3])),
            float(np.degrees(Rotation.from_matrix(t[:3, :3]).magnitude()))]


def passive_dll():
    path = LOCAL / "B2/b2_servol_win.dll"
    require(hashlib.sha256(path.read_bytes()).hexdigest() == DLL_SHA, "Unexpected read-only build")
    with os.add_dll_directory(str(path.parent)):
        lib = ct.CDLL(str(path))
    for symbol in ("request_control", "request_air_off", "begin_path", "send_xyz", "stop_safe"):
        require(not hasattr(lib, symbol), "Wrong DLL variant")
    lib.open_connection.argtypes = [ct.c_char_p]
    lib.feedback.argtypes = [ct.POINTER(ct.c_double)]
    lib.close_connection.argtypes = []
    return lib


def feedback(lib):
    a = np.empty(28)
    require(lib.feedback(a.ctypes.data_as(ct.POINTER(ct.c_double))) == 0, "No feedback")
    require(np.isfinite(a).all() and 0 <= a[27] < .25, "Invalid or stale feedback")
    require(a[25] == a[26] == 0, "Unexpected grant or alarm")
    require(a[23] in (1, 3) and a[21] <= 0.5 and a[22] <= 0.1, "Not stationary")
    return a


def summarize(frames, received):
    a = np.asarray(frames)
    require(len(a) >= 3 and np.all(np.diff(a[:, 20]) == 1) and
            np.all(np.diff(a[:, 19]) > 0) and np.all(np.diff(a[:, 18]) > 0),
            "Discontinuous DRFL samples")
    require(a[0, 18] < received < a[-1, 18] and np.max(np.diff(a[:, 18])) < .25,
            "Host receive time not bracketed")
    require(np.ptp(a[:, 12:18], axis=0).max() <= .05 and
            np.linalg.norm(a[:, :3] - a[0, :3], axis=1).max() <= .25, "Pose changed")
    offsets = [np.linalg.inv(transform(r[6:12])) @ transform(r[:6]) for r in a]
    mm, deg = np.max([difference(t) for t in offsets], axis=0)
    i = int(np.argmin(abs(a[:, 18] - received)))
    f = a[i]
    return dict(posx=f[:6].tolist(), flange=f[6:12].tolist(), posj=f[12:18].tolist(),
                flange_from_tcp=offsets[i].tolist(), max_tcp_mm=float(mm), max_tcp_deg=float(deg),
                tcp_zero_verified=bool(mm <= ZERO_MM and deg <= ZERO_DEG),
                packets=len(a), controller_sync_s=float(f[19]), seq=int(f[20]),
                state=int(f[23]), safety=int(f[24]), nearest_ms=float(1000*(f[18]-received)),
                bracket_ms=((a[:, 18]-received)*1000).tolist())


def stream_config(rs):
    cfg = rs.config()
    cfg.disable_all_streams()
    cfg.disable_stream(rs.stream.accel)
    cfg.disable_stream(rs.stream.gyro)
    cfg.enable_stream(rs.stream.color, 1280, 720, rs.format.bgr8, 30)
    cfg.enable_stream(rs.stream.depth, 1280, 720, rs.format.z16, 30)
    return cfg


def acquire(lib, rs):
    pipe = rs.pipeline()
    profile = pipe.start(stream_config(rs))
    try:
        dev = profile.get_device()
        require("d435i" in dev.get_info(rs.camera_info.name).lower(), "Expected D435i")
        require({p.stream_type() for p in profile.get_streams()} == {rs.stream.color, rs.stream.depth},
                "Unexpected active stream")
        scale = dev.first_depth_sensor().get_depth_scale()
        require(0 < scale < 0.1, "Invalid depth scale")
        align = rs.align(rs.stream.color)
        for _ in range(30):
            pipe.wait_for_frames(3000)
        frames = [feedback(lib)]
        for _ in range(8):
            fs = pipe.wait_for_frames(2000)
            received = time.perf_counter()
            f = feedback(lib)
            if f[20] != frames[-1][20]:
                frames.append(f)
        deadline = received + .3
        while frames[-1][18] <= received and time.perf_counter() < deadline:
            time.sleep(.005)
            f = feedback(lib)
            if f[20] != frames[-1][20]:
                frames.append(f)
        robot = summarize(frames, received)
        color, depth = fs.get_color_frame(), fs.get_depth_frame()
        require(color and depth, "Incomplete frameset")
        aligned = align.process(fs)
        rgb = np.asanyarray(aligned.get_color_frame().get_data()).copy()
        raw = np.asanyarray(aligned.get_depth_frame().get_data()).copy()
        require(rgb.shape == (720, 1280, 3) and rgb.dtype == np.uint8 and
                raw.shape == (720, 1280) and raw.dtype == np.uint16, "Stream mismatch")
        def stamp(frame):
            return dict(number=frame.get_frame_number(), timestamp_ms=frame.get_timestamp(),
                        domain=str(frame.get_frame_timestamp_domain()))
        intr = color.profile.as_video_stream_profile().intrinsics
        meta = dict(depth_scale=scale, color=stamp(color), depth=stamp(depth),
                    host_receive_s=received, robot=robot, calibration=calibration(),
                    sdk_color_diagnostic=[intr.fx, intr.fy, intr.ppx, intr.ppy, *intr.coeffs],
                    resolution=[1280, 720], fps=30, aligned_to="raw_color", imu=False,
                    utc=datetime.now(timezone.utc).isoformat())
        return rgb, raw, meta
    finally:
        pipe.stop()


def capture(slot):
    import cv2
    import pyrealsense2 as rs
    target = SAMPLES / slot
    require(not target.exists(), "Sample already exists")
    host = str(ipaddress.IPv4Address(os.environ["ROBOT_HOST"])).encode()
    lib = passive_dll()
    try:
        rc = lib.open_connection(host)
        require(rc == 0, f"Read-only connection error {rc}")
        feedback(lib)
        rgb, raw, meta = acquire(lib, rs)
    finally:
        require(lib.close_connection() == 0, "Read-only close error")
    target.mkdir(parents=True)
    require(cv2.imwrite(str(target / "color.png"), rgb), "PNG write failed")
    np.save(target / "depth.npy", raw, allow_pickle=False)
    (target / "metadata.json").write_text(json.dumps(meta, indent=2, allow_nan=False))
    print(slot, "saved", {k:meta["robot"][k] for k in ("packets","max_tcp_mm","max_tcp_deg","nearest_ms")})


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("slot", choices=["01", "02", "03"])
    capture(parser.parse_args().slot)
