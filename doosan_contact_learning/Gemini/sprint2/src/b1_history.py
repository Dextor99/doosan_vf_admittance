"""Recheck the historical ft20_run02 session. No connection to robot or XJC."""
import argparse
import csv
import json
from pathlib import Path

import numpy as np

from b1_analysis import design, fit, PARAMS
from b1_xjc import OUT, AXES

ARCHIVE = "historical_2026_11_08_not_current"


def audit(source):
    records = list(csv.DictReader(source.read_text().splitlines()))
    if len(records) != 20 or [i+1 for i,r in enumerate(records) if r["split"]=="valid"] != [4,8,12,16,20]:
        raise ValueError("unexpected historic split")
    if any(r["split"] not in ("train","valid") for r in records):
        raise ValueError("unexpected historic label")
    q = np.array([[float(r[k]) for k in ("qx","qy","qz","qw")] for r in records])
    y = np.array([[float(r[k.lower()]) for k in AXES] for r in records])
    train = np.array([r["split"]=="train" for r in records])
    # The old CSV already stores q_BS, including its installation rotation.
    model, err = fit(design(q, [0,0,0,1]), y, train)
    return model, q, y, err, train


def export_history(folder):
    source = folder/"data/ft20_run02.csv"
    status = source.with_suffix(".csv.status").read_text().splitlines()
    if not {"state=COMPLETE", "captured_poses=20", "expected_poses=20"}.issubset(status):
        raise ValueError("incomplete archive")
    meta = source.with_suffix(".csv.meta").read_text().splitlines()
    if "q_flange_sensor=0,0,0,1" not in meta:
        raise ValueError("unrecognized historical mounting")
    model, q, y, err, train = audit(source)
    legacy = (folder/"output/ft20_run02_model.txt").read_text().splitlines()
    ref = dict(line.split("=", 1) for line in legacy if "=" in line)
    diff = max(abs(model["parameters"][k]-float(ref[k])) for k in PARAMS)
    if diff > 1e-9:
        raise ValueError("legacy parameter mismatch")
    model.update(scope=ARCHIVE, q_flange_sensor=[0,0,0,1], max_cpp_difference=diff)
    OUT.mkdir(parents=True, exist_ok=True)
    # Explicitly separate historical evidence from current B1.2 deliverables.
    (OUT/"historical_20_model.json").write_text(json.dumps(model, indent=2, allow_nan=False)+"\n")
    with (OUT/"historical_20_poses.csv").open("w", newline="") as f:
        w = csv.writer(f, lineterminator="\n")
        w.writerow(["scope","index","split","qx","qy","qz","qw",
                    *(k.lower() for k in AXES), *("residual_"+k for k in AXES)])
        for i in range(20):
            w.writerow([ARCHIVE, i+1, "train" if train[i] else "valid", *q[i], *y[i], *err[i]])
    print("Historical model only, 15 training / 5 withheld. Max parameter delta", diff)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("legacy_folder", type=Path)
    export_history(parser.parse_args().legacy_folder)
