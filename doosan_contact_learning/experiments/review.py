"""Read-only review of archived T15 data and optional historical sensor logs."""
import argparse
from collections import defaultdict
from decimal import Decimal
import csv
import hashlib
import json
import math
import os
from pathlib import Path

import numpy as np

from .records import ROOT, record_run
from .sensitivity import FACTORS, save


def read(path):
    with path.open(encoding="utf-8", newline="") as stream:
        return list(csv.DictReader(stream))


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def depth_counts(pairs):
    return [dict(threshold_mm=d, pairs=len(pairs), **{
        mode: sum(Decimal(str(p[mode+"_final_depth_m"])) >= Decimal(str(d))/1000 for p in pairs)
        for mode in ("off", "on")}) for d in (4.90, 4.95, 4.98, 5.00)]


def peaks(pairs, commands):
    keys = (*FACTORS, "case")
    grouped = defaultdict(list)
    for row in commands:
        grouped[tuple(row[k] for k in keys)].append(row)
    if len(grouped) != len(pairs):
        raise ValueError("Unmatched T15 conditions")
    result = []
    for pair in pairs:
        group = grouped.pop(tuple(pair[k] for k in keys))
        peak = max(math.hypot(float(r["feedback_x_task_n"]), float(r["feedback_y_task_n"]))
                   for r in group)
        result.append(dict(**{k: pair[k] for k in keys}, cycles=len(group), feedback_peak_n=peak))
    return result


def logs(rec, root):
    os.environ.setdefault("MPLCONFIGDIR", str(ROOT/".tmp"/"matplotlib"))
    from matplotlib.figure import Figure

    fig = Figure(figsize=(11, 8), constrained_layout=True)
    axes_plot = fig.subplots(4, 2, sharex="col")
    baseline = root/"results"/"offset_baseline_20261112.csv"
    files = [baseline]
    rows = [r for r in read(baseline) if r["group"] == "baseline"]
    axes = []
    for key in ("fx_n", "fy_n", "fz_n", "mx_nm", "my_nm", "mz_nm"):
        x = np.array([float(r[key]) for r in rows])
        axes.append(dict(axis=key, frames=len(x), mean=x.mean(), std=x.std(ddof=1),
                         span=np.ptp(x), second_minus_first=x[len(x)//2:].mean()-x[:len(x)//2].mean()))
    save(rec.path/"baseline.csv", axes)
    audit = []
    for column, tag in enumerate(("153058_64855", "154440_66032")):
        path = root/"logs"/f"sdu_6d_20261112_{tag}.csv"
        config, stop = (Path(str(path)+suffix) for suffix in (".config.txt", ".stop.txt"))
        files.extend([path, config, stop])
        settings = dict(line.split("=", 1) for line in config.read_text().splitlines() if line)
        data = read(path)
        def xyz(row, prefix):
            return [float(row[f"{prefix}_{a}_mm"]) for a in "xyz"]
        timeline = []
        last_seq = last_time = None
        for r in data:
            t = float(r["time_s"])
            seq = r.get("robot_sequence")
            fresh = seq is not None and seq != last_seq
            gap = t-last_time if fresh and last_time is not None else None
            if fresh:
                last_time, last_seq = t, seq
            actual, target = xyz(r, "actual"), xyz(r, "target")
            ctrl = xyz(r, "controller") if "controller_x_mm" in r else None
            timeline.append(dict(time_s=t, seq=seq, new_feedback_interval_s=gap,
                hold=r.get("tracking_hold"), host_skew_ms=float(r["skew_ms"]),
                error_mm=math.dist(actual, target), target_mm=math.dist(target, xyz(data[0], "target")),
                actual_mm=math.dist(actual, xyz(data[0], "actual")),
                controller_error_mm=math.dist(ctrl, actual) if ctrl else None,
                moment_nm=math.hypot(*(float(r["control_m"+a]) for a in "xyz"))))
        save(rec.path/f"{tag}.csv", timeline)
        axes_plot[0, column].set_title(tag+"   /   "+str(len(data))+" logged cycles")
        time = [r["time_s"] for r in timeline]
        for ax, fields, unit in zip(axes_plot[:, column],
                [("target_mm", "actual_mm"), ("error_mm", "controller_error_mm"),
                 ("host_skew_ms", "update_ms"), ("moment_nm",)],
                ["From start (mm)", "Tracking (mm)", "Timing (ms)", "Moment (N m)"]):
            for field, color in zip(fields, ("#007e78", "#c45925")):
                if field == "update_ms":
                    values = [1000*r["new_feedback_interval_s"] if r["new_feedback_interval_s"]
                              else None for r in timeline]
                else:
                    values = [r[field] for r in timeline]
                if any(v is not None for v in values):
                    ax.plot(time, values, "." if field == "update_ms" else "-", label=field, color=color)
            ax.fill_between(time, 0, 1, where=[r["hold"]=="1" for r in timeline],
                            transform=ax.get_xaxis_transform(), color="#708a98", alpha=.16)
            ax.set_ylabel(unit)
            ax.legend(fontsize=8, loc="upper left", ncol=2)
        axes_plot[-1, column].set_xlabel("Logged time (s)")
        gaps = [r["new_feedback_interval_s"] for r in timeline if r["new_feedback_interval_s"]]
        audit.append(dict(source=path.name, rows=len(data), duration_s=timeline[-1]["time_s"],
            last_mm=timeline[-1]["error_mm"], max_mm=max(r["error_mm"] for r in timeline),
            max_host_skew_ms=max(float(r["host_skew_ms"]) for r in timeline),
            repeated_seq=len(data)-len(gaps)-1 if last_seq is not None else None,
            median_update_s=np.median(gaps) if gaps else None,
            hold_rows=sum(r["hold"]=="1" for r in timeline) if timeline[0]["hold"] is not None else None,
            sensor_to_tcp_m=settings["sensor_to_tcp_m"].strip(),
            stop_record=" ".join(stop.read_text().splitlines()), root_cause="unknown"))
    save(rec.path/"hardware_log_audit.csv", audit)
    fig.suptitle("Historical 6D tracking   /   Shading = recorded target hold")
    fig.savefig(rec.path/"figures"/"tracking.png", dpi=125)
    rec.summary["historical_inputs"] = {p.relative_to(root).as_posix(): digest(p) for p in files}


def run(folder, legacy=None):
    with record_run("review", folder/"config.json") as rec:
        meta = json.loads((folder/"manifest.json").read_bytes())
        if meta["stage"] != "closed_loop" or meta["status"] != "completed":
            raise ValueError("Need a completed T15 run")
        for name in ("config.json", "pairs.csv", "commands.csv"):
            if digest(folder/name) != meta["artifact_sha256"][name]:
                raise ValueError(f"Changed source {name}")
        pairs = read(folder/"pairs.csv")
        signals = peaks(pairs, read(folder/"commands.csv"))
        save(rec.path/"depth_counts.csv", depth_counts(pairs))
        save(rec.path/"feedback.csv", signals)
        values = [r["feedback_peak_n"] for r in signals]
        rec.summary.update(source=meta["run_id"], pairs=len(pairs), feedback_peak_n=[min(values), max(values)])
        if legacy:
            logs(rec, legacy)
    return rec.path


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    parser.add_argument("--legacy", type=Path)
    args = parser.parse_args()
    print(run(args.folder, args.legacy))
