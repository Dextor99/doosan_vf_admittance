"""Offline one-pose bias update after an acknowledged stationary hardware tare."""
import csv
import json
import os
from pathlib import Path
import subprocess

import numpy as np

from b1_analysis import PARAMS, design, rotation
from b1_history import audit
from b1_tare import check
from b1_xjc import LOCAL, OUT


def rebase(p, reference, verify):
    if reference.shape != (30, 11) or verify.shape != (100, 11):
        raise ValueError("reference and repeat check must be separate complete captures")
    rows = np.vstack([reference, verify])
    if np.any(np.diff(rows[:, 0]) <= 0) or np.max(np.diff(rows[:, 0])) > .5:
        raise ValueError("incomplete or overlapping windows")
    check(reference, False)
    check(verify, False)
    rot = rotation(rows[:, 1:5])
    if np.degrees((rot[0].inv()*rot).magnitude()).max() > .05:
        raise ValueError("pose changed")
    a = design(rows[:, 1:5], [0, 0, 0, 1])
    updated = p.copy()
    updated[4:] = (reference[:, 5:]-a[:30, :, :4]@p[:4]).mean(0)
    if not np.isfinite(updated).all():
        raise ValueError("invalid model")
    return updated, verify[:, 5:]-a[30:]@updated


def export_trace(folder, report, updated, captures, epoch):
    phases = list(zip(("before", "reference", "verify"), captures))
    late = sorted(folder.glob("repeat_*.npy"))
    if late:
        rows = np.load(late[0], allow_pickle=False)
        check(rows, False)
        q0 = rotation(report["q_BS_xyzw"])
        if (rows.shape != (30, 11) or rows[0, 0] <= captures[-1][-1, 0]
                or np.degrees((q0.inv()*rotation(rows[:, 1:5])).magnitude()).max() > .05):
            raise ValueError("different pose or time")
        r = rows[:, 5:]-design(rows[:, 1:5], [0,0,0,1])@updated
        report["delayed"] = dict(start_s=rows[0, 0]-epoch, n=len(rows),
                                 mean_residual=r.mean(0).tolist())
        phases.append(("delayed", rows))
    with (OUT/"stationary_trace.csv").open("w", newline="") as f:
        w = csv.writer(f, lineterminator="\n")
        w.writerow("phase elapsed_from_ack_s qx qy qz qw fx fy fz mx my mz".split())
        for label, rows in phases:
            w.writerows([label, t-epoch, *values] for t, *values in rows)


def run(folder, refit, calibration, device):
    entries = [s.split() for s in (folder/"transaction.log").read_text().splitlines()]
    if [e[1] for e in entries] != ["unlock_requested", "unlock_acknowledged",
                                    "tare_requested", "tare_acknowledged"]:
        raise ValueError("missing acknowledgement")
    before, ref, valid = [np.load(folder/(name+".npy"), allow_pickle=False)
                          for name in ("before", "reference", "verify")]
    check(before, True)
    if not before[-1, 0] < float(entries[0][0]) <= float(entries[-1][0]) < ref[0, 0]:
        raise ValueError("invalid session order")
    historic = audit(OUT/"historical_20_poses.csv")[0]
    params = dict(s.split("=") for s in refit.read_text().splitlines() if "=" in s)
    p = np.array([float(params[k]) for k in PARAMS])
    np.testing.assert_allclose(p, [historic["parameters"][k] for k in PARAMS], atol=1e-10, rtol=0)
    updated, residual = rebase(p, ref, valid)
    meta = ("xjc_ft_session_v1\nserial="+device+"\npose_frame=flange\n"
            "q_flange_sensor=0,0,0,1\nmodbus=station1_fc04_start0_count12_be_float_115200_8n1\n")
    model = folder/"stationary_model.txt"
    samples = folder/"verify.csv"
    applied = folder/"compensated.csv"
    for path in (model, samples):
        with Path(str(path)+".meta").open("x") as f:
            f.write(meta)
    with model.open("x") as f:
        print("# FT static gravity calibration model V1", file=f)
        for key, val in zip(PARAMS, updated):
            print(f"{key}={val:.17g}", file=f)
    with samples.open("x", newline="") as f:
        w = csv.writer(f, lineterminator="\n")
        w.writerow("split stamp_s qx qy qz qw fx fy fz mx my mz".split())
        w.writerows(["valid", *row] for row in valid)
    subprocess.run([calibration, "apply", samples, model, applied], check=True)
    cpp = np.loadtxt(applied, delimiter=",", skiprows=1, usecols=range(8, 14))
    np.testing.assert_allclose(cpp, residual, atol=1e-10, rtol=0)
    report = dict(scope="SAFE_OFF stationary repeat only, not B1.2 or force control",
                  source="ft20_run02 training set + 30 new post-tare samples",
                  parameters=dict(zip(PARAMS, updated.tolist())), center_mm=historic["center_mm"],
                  q_flange_sensor=[0, 0, 0, 1], q_BS_xyzw=rotation(ref[:, 1:5]).mean().as_quat().tolist(),
                  n_verify=len(valid), repeat_mean=residual.mean(0).tolist(),
                  repeat_rmse=np.sqrt(np.mean(residual**2, axis=0)).tolist(),
                  repeat_max_abs=np.max(abs(residual), axis=0).tolist(),
                  max_cpp_delta=float(abs(cpp-residual).max()))
    for name, rows in zip(("before", "reference", "repeat"), (before, ref, valid)):
        report[name] = dict(n=len(rows), mean=rows[:, 5:].mean(0).tolist(),
                            sample_sd=rows[:, 5:].std(0, ddof=1).tolist())
    export_trace(folder, report, updated, (before, ref, valid), float(entries[-1][0]))
    text = json.dumps(report, indent=2, allow_nan=False)+"\n"
    (folder/"stationary_model.txt.reference").write_text(text)
    (OUT/"stationary_rebase.json").write_text(text)
    print(text)


if __name__ == "__main__":
    run(LOCAL/"stationary_r106", LOCAL/"stationary_r106/refit20.txt", os.environ["FT_CALIBRATION"],
        os.environ["XJC_BY_ID"])
