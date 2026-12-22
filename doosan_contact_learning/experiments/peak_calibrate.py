"""Freeze R2 family scores before any diagnostic branch is simulated."""
import argparse
from itertools import combinations
import json
from pathlib import Path

import numpy as np

from policy.envelope import Bounds, Envelope, Uncertainty, peg_predictions
from policy.load_model import BLOCKS, TIMES
from .calibrate import quantile
from .decision_data import project
from .identify import checked
from .peak_data import CONFIG, inputs, jobs, read
from .peg_dual import save, windows
from .peg_pilot import classify
from .records import record_run, _write_json, _sha256

CHANNELS = Bounds._fields
SIGN = np.array([-1, 1, 1, -1, 1, 1])


def peaks(w):
    """True task +Z. Negate lower constraints so larger is worse in all channels."""
    if w.shape != (401, 6) or not np.isfinite(w).all():
        raise ValueError("invalid peak trace")
    f, m = w[:, :3], w[:, 3:]
    values = np.column_stack((f[:, 2], -f[:, 2], np.linalg.norm(f[:, :2], axis=1),
                              -m[:, 2], m[:, 2], np.linalg.norm(m[:, :2], axis=1)))
    segments = np.stack([values[i:i+81] for i in range(0, 400, 80)])
    return segments.max(axis=1), segments.argmax(axis=1)*.25 + np.arange(5)[:, None]*20


def family(job, model, radii, base, meta=None):
    settings, parent, group, actions, path = job
    eid = parent["episode_id"]

    def file(name):
        rel = eid+"/"+name
        return checked(path/rel, meta["artifact_sha256"][rel]) if meta else path/rel

    log = json.loads(file("sensors.json").read_bytes())["decision"]
    view = project({k: log[k]["frames"] for k in ("vision", "wrist", "pose")},
                   1200, .00025, settings["sensors"], selected=True)
    modes, _ = classify(view, settings)
    status = json.loads(file("status.json").read_bytes())
    if (not modes or status["status"] != "ok" or status["modes"] != "|".join(modes)
            or view != json.loads(file("visible.json").read_bytes())):
        raise ValueError("invalid R2 observation")
    error = np.array([status["e"+k+"_m"] for k in "xyz"])
    vision = view["vision"]["values"][-1]
    u = Uncertainty(vision["axis"], vision["half_width_m"], base["fixed_angle_rad"],
                    vision["half_angle_rad"])
    limits = Bounds(**base["example_limits"])
    for mode in modes:
        rows = {}
        for action, delta in actions.items():
            trace = np.load(file(action+".npy"))
            if (trace.shape != (401, 11) or not np.isfinite(trace).all()
                    or not np.array_equal(trace[:, 0], np.arange(1200, 1601))):
                raise ValueError("bad peak grid")
            w = trace[:, -6:]
            _, mean, impulse = windows(w, 80, .00025)
            peak, time = peaks(w)
            predictions = list(peg_predictions(model, radii, [mode], view, delta))
            check = Envelope(predictions, [mode], u, limits).check(1.)
            upper = np.array([row.bounds for row in check.rows])*SIGN
            nominal = np.array([p.nominal for p in predictions])
            ce = np.array([p.sensitivity @ error for p in predictions])
            axis = np.array(u.axis)
            bending = np.linalg.norm(np.cross(nominal[:, 3:], axis), axis=1)
            contact = trace[:, 1] > 0
            switches = np.array([np.any(np.diff(contact[i:i+81])) for i in range(0, 400, 80)])
            rows[action] = dict(upper=upper, peak=peak, time=time, switches=switches,
                                mean=mean, impulse=impulse, depth=-trace[-1, 4],
                                residual=mean-nominal, conditional=mean-nominal-ce,
                                bending_pred_nm=float(bending.max()),
                                bending_error=float(peak[:, 5].max()-bending.max()))
        yield group["group_id"], mode, rows


def scores(rows, candidates):
    """One maximum per family and mode. T24b and T25b are frozen separately."""
    excess = np.maximum(0., np.stack([r["peak"]-r["upper"] for r in rows.values()]))
    result = dict(zip(CHANNELS, excess.max(axis=(0, 1)).tolist()))
    for name in ("residual", "conditional"):
        for block, sl in BLOCKS.items():
            result[name+"_"+block] = max(float(np.linalg.norm(r[name][:, sl], axis=1).max())
                                         for r in rows.values())
    err = [rows[k]["bending_error"] for k in candidates]
    if len(err) != 11:
        raise ValueError("expected 11 bending candidates")
    result["absolute_nm"] = max(map(abs, err))
    result["paired_nm"] = max(abs(a-b) for a, b in combinations(err, 2))
    return result


def freeze(records, target):
    if len(records) != 42 or len({r["group_id"] for r in records}) != 42:
        raise ValueError("expected 42 distinct calibration families")
    params = {}
    for mode in ("mouth", "inside"):
        part = [r for r in records if r["mode"] == mode]
        if len(part) != 21 or len({r["group_id"] for r in part}) != 21:
            raise ValueError("expected 21 independent calibration families per mode")
        params[mode] = {key: quantile([r[key] for r in part], target)
                        for key in part[0] if key not in ("mode", "group_id")}
    return params


def run(data):
    with record_run("peak_calibrate", CONFIG) as rec:
        cfg = rec.parameters
        plan, split, settings, model, radii, base = inputs(cfg)
        meta = json.loads((data/"manifest.json").read_bytes())
        if (meta["stage"] != "peak_data" or meta["status"] != "completed"
                or meta["parameters"] != cfg or read(data, meta, "summary.json")["role"] != "residual_cal"
                or read(data, meta, "split.json") != split):
            raise ValueError("not frozen calibration data")
        selected = jobs(plan, split, settings, data, "residual_cal")
        records = [dict(group_id=gid, mode=mode, **scores(rows, split["candidates"]))
                   for job in selected for gid, mode, rows in family(job, model, radii, base, meta)]
        params = freeze(records, cfg["target"])
        save(rec.path/"scores.csv", records)
        file = rec.path/"calibration.json"
        _write_json(file, dict(config=cfg, params=params, ids=sorted(r["group_id"] for r in records),
                               split_sha256=_sha256(data/"split.json"), action_release=False))
        rec.event("frozen", _sha256(file))
        rec.summary.update(data_run=data.name, manifest_sha256=_sha256(data/"manifest.json"),
                           calibration_sha256=_sha256(file), families=len(selected), action_release=False)
    return rec.path


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("data", type=Path)
    print(run(parser.parse_args().data))
