"""Stationary check. All offsets are local software offsets, never written to the XJC."""
import argparse
import csv
import json
import math
import time

import numpy as np

from b1_xjc import AXES, FS, LOCAL, OUT, capture, stats

G = 9.80665
PHASES = ("empty", "loaded", "unloaded")


def mass_check(mass, empty):
    if not math.isfinite(mass) or mass <= 0:
        raise ValueError("actual positive weighed mass required")
    if np.max(abs(empty[:, 3])) + G*mass >= FS[2]:
        raise ValueError("insufficient Fz range even for static load")


def evaluate(frames, mass):
    if len(frames) != 3:
        raise ValueError("three phases required")
    mass_check(mass, frames[0])
    for x, duration in zip(frames, (10, 5, 5)):
        if (x.ndim != 2 or x.shape[1] != 7 or len(x) < 3 or not np.isfinite(x).all()
                or x[-1, 0] < duration or not 0 <= x[0, 0] < .25
                or np.any(np.diff(x[:, 0]) <= 0) or np.diff(x[:, 0]).max() > .25
                or np.any(abs(x[:, 1:]) >= FS)):
            raise ValueError("invalid time series or saturation")
    means = np.array([x[:, 1:].mean(axis=0) for x in frames])
    tare, delta, residual = means[0], means[1]-means[0], means[2]-means[0]
    mag = abs(delta[2])
    error = abs(mag-mass*G)/(mass*G)
    cross = np.linalg.norm(delta[:2])/mag if mag else None
    passed = bool(error < .05 and cross is not None and cross < .10
                  and np.max(abs(residual[:3])) <= .30)
    return dict(passed=passed, kg=mass, expected_N=mass*G, tare=tare.tolist(),
                change=delta.tolist(), return_delta=residual.tolist(),
                relative_error=error, cross_ratio=cross)


def snapshot(frames, mass=None):
    OUT.mkdir(parents=True, exist_ok=True)
    check = evaluate(frames, mass) if len(frames) == 3 else {}
    np.savetxt(OUT/"b1_static_trace.csv", frames[0], delimiter=",",
               header="elapsed_s,Fx,Fy,Fz,Mx,My,Mz", comments="", fmt="%.17g")
    with (OUT/"b1_linearity.csv").open("w", newline="") as f:
        writer = csv.writer(f, lineterminator="\n")
        writer.writerow(["phase","axis","unit","mass_kg","n","seconds","Hz","jitter_ms",
                         "raw_mean","sample_sd","raw_min","raw_max","peak_fraction_fs",
                         "software_delta","abs_relative_error","xy_over_abs_z","B1_1_pass"])
        for phase, x in zip(PHASES, frames):
            s = stats(x)
            mean = s["mean"]
            for i, axis in enumerate(AXES):
                writer.writerow([phase, axis, "N" if i < 3 else "Nm",
                                 mass if phase == "loaded" else 0, s["n"], s["seconds"], s["hz"],
                                 s["jitter_ms"], mean[i], s["sd"][i], x[:, i+1].min(), x[:, i+1].max(),
                                 s["peak_fraction"][i], mean[i]-frames[0][:, i+1].mean(),
                                 check.get("relative_error"), check.get("cross_ratio"),
                                 check.get("passed", "pending")])
    return check


def stage(phase, mass=None):
    paths = [LOCAL/(p+".npy") for p in PHASES]
    idx = PHASES.index(phase)
    if idx == 0:
        LOCAL.mkdir(parents=True, exist_ok=True)
        for p in [*paths, LOCAL/"mass.json"]:
            if p.exists():
                p.rename(p.with_suffix(f".{time.time_ns()}.backup"))
    frames = [np.load(p, allow_pickle=False) for p in paths[:idx]]
    if idx:
        if paths[idx].exists() or time.time()-paths[0].stat().st_mtime > 1800:
            raise RuntimeError("repeat from empty with a fresh baseline")
        mass_check(mass, frames[0])
        if idx == 2 and mass != json.loads((LOCAL/"mass.json").read_text()):
            raise ValueError("mass changed")
    x = capture(phase, 10. if not idx else 5.)
    if idx == 1:
        (LOCAL/"mass.json").write_text(json.dumps(mass, allow_nan=False))
    result = snapshot(frames+[x], mass)
    if idx:
        print("Software delta", (x[:, 1:]-frames[0][:, 1:].mean(0)).mean(0))
    if result:
        print(json.dumps(result, indent=2))
    return result


def gate():
    paths = [LOCAL/(p+".npy") for p in PHASES]
    if (not all(p.is_file() for p in paths)
            or time.time()-paths[-1].stat().st_mtime > 1800
            or any(b.stat().st_mtime <= a.stat().st_mtime for a, b in zip(paths, paths[1:]))):
        raise RuntimeError("fresh B1.1 measurements required")
    mass = json.loads((LOCAL/"mass.json").read_text())
    result = evaluate([np.load(p, allow_pickle=False) for p in paths], mass)
    if not result["passed"]:
        raise RuntimeError("B1.1 failed, motion blocked")
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("phase", choices=PHASES)
    parser.add_argument("--test-mass-kg", type=float)
    parser.add_argument("--confirmed-static", action="store_true",
                        help="operator verified static arm and the specified load state")
    args = parser.parse_args()
    if not args.confirmed_static or (args.phase != "empty" and args.test_mass_kg is None):
        parser.error("confirm static state and supply actual mass for loaded/unloaded")
    result = stage(args.phase, args.test_mass_kg)
    if result and not result["passed"]:
        raise SystemExit(1)
