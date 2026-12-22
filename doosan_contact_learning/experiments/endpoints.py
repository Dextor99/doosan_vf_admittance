"""T30a. Independent peg replay metrics and hand-checkable contract examples."""
from collections import Counter
import csv
import json
from math import pi

import numpy as np

from tasks.endpoints import SlotPoint, SurfacePoint, peg, placement, surface
from . import branch
from .identify import checked
from .peg_dual import save
from .records import ROOT, _write_json, record_run

CONFIG = ROOT/"configs"/"endpoints.json"


def examples(cfg):
    def point(i, contact=True):
        return SurfacePoint(i*.001, 0., (0, 0, 1), (0, 0, .3), contact)

    def slot(mm, **kw):
        return SlotPoint((0., 0., mm*.001), **kw)

    path = [point(i) for i in range(11)]
    held = [slot(0), slot(1)]+[slot(3)]*6
    free = [slot(3, released=True)]*6
    result = {}
    for name, samples in dict(path=path, repeat=path+path[::-1], jump=path[::2],
                              lost=path[:5]+[point(5, False)]+path[6:]).items():
        result["surface_"+name] = surface(samples, cfg["surface"], .02)
    for name, samples in dict(held=held, released=held+free, drop=held+free+[slot(2, released=True)],
                              wrong=[slot(0, yaw_rad=pi)]+held[1:], reverse=held[:2]+held).items():
        result["placement_"+name] = placement(samples, cfg["placement"], .02)
    fixture = dict(peg_radius_m=.005, bore_radius_m=.0055, chamfer_m=.001, clamp_rad=0.)
    for name, x, z, failure in (("held", 0., .012, ""), ("outside", .002, .012, ""),
                                ("withdrawn", 0., .013, ""), ("overload", 0., .012, "load_violation")):
        positions = [(x, 0., .017), *([(x, 0., .012)]*6), (x, 0., z)]
        result["peg_"+name] = peg(positions, np.zeros(len(positions)), fixture, cfg["peg"], .02,
                                  failure=failure)
    return result


def replay(cfg):
    labels = ROOT/"outputs"/"labels"/cfg["labels_run"]
    meta = json.loads(checked(labels/"manifest.json", cfg["manifest_sha256"]).read_bytes())
    params = meta["parameters"]
    data = ROOT/"outputs"/"branch"/params["branch_run"]
    source = json.loads(checked(data/"manifest.json", params["manifest_sha256"]).read_bytes())
    if (meta["stage"] != "labels" or source["stage"] != "branch"
            or any(m["status"] != "completed" for m in (meta, source))
            or cfg["action_release"] is not False or cfg["training"] is not False):
        raise ValueError("expected diagnostic archives")
    jobs, _, context = branch.inputs(source["parameters"])
    parents = {j[1]["episode_id"]: j[1] for j in jobs}
    limits = context[-1].base["example_limits"]

    def array(name):
        return np.load(checked(data/name, source["artifact_sha256"][name]))

    with checked(labels/"labels.csv", meta["artifact_sha256"]["labels.csv"]).open() as stream:
        rows = list(csv.DictReader(stream))
    with checked(data/"branches.csv", source["artifact_sha256"]["branches.csv"]).open() as stream:
        outcomes = {r["trace"]: r for r in csv.DictReader(stream)}
    for row in rows:
        ref = outcomes.pop(row["trace"])
        eid = ref["episode_id"]
        prefix = array(eid+"/trace.npy")[:branch.START]
        trace = array(ref["trace"])
        steps = np.vstack((trace[:, :-1].reshape(-1, trace.shape[-1]), trace[-1, -1]))
        xyz = np.vstack((prefix[:, 1:4], steps[:, 4:7]))
        pen = np.r_[prefix[:, 7], steps[:, 3]]
        w = trace[:, :, -6:].reshape(-1, 6)
        overload = (-w[:, 2].min() > limits["resistance_max_n"]
                    or -w[:, 2].max() < limits["resistance_min_n"]
                    or w[:, 5].min() < limits["torsion_min_nm"]
                    or w[:, 5].max() > limits["torsion_max_nm"]
                    or np.hypot(w[:, 0], w[:, 1]).max() > limits["lateral_max_n"]
                    or np.hypot(w[:, 3], w[:, 4]).max() > limits["bending_max_nm"])
        if overload != (ref["exit"] == "load_violation"):
            raise ValueError("load stop mismatch")
        failure = "" if ref["exit"] == "horizon" else ref["exit"]
        score = peg(xyz, pen, parents[eid], cfg["peg"], branch.DT, fork=branch.START,
                    first=branch.START+branch.STEPS, failure=failure)
        errors = [abs(score[k]-float(row[k])) for k in ("p0", "p1", "ph", "current")]
        yield dict(episode_id=eid, group_id=ref["group_id"], trial=ref["trial"], phase=ref["phase"],
                   first=ref["first"], trace=ref["trace"], source_exit=ref["exit"], max_progress_difference=float(max(errors)),
                   completion_changed=score["completed"] != (row["completed"] == "True"),
                   failure_changed=score["failure"] != row["failure"], **score)
    if outcomes:
        raise ValueError("incomplete label archive")


def run():
    with record_run("endpoints", CONFIG) as rec:
        cfg = rec.parameters
        rows = [dict(schema_version=1, run_id=rec.path.name, task_id="peg", split_role="diagnostic",
                     source_run_id=cfg["labels_run"], **r) for r in replay(cfg)]
        save(rec.path/"peg.csv", rows)
        cases = examples(cfg)
        _write_json(rec.path/"examples.json", cases)
        rec.summary.update(branches=len(rows), families=len({r["group_id"] for r in rows}),
                           completed=sum(r["completed"] for r in rows),
                           failures=dict(Counter(r["failure"] for r in rows if r["failure"])),
                           prefix_invalid_families=len({r["group_id"] for r in rows if r["prefix_invalid"]}),
                           branch_invalid=sum(r["branch_invalid"] for r in rows),
                           progress_changed=sum(r["max_progress_difference"] > 1e-12 for r in rows),
                           completion_changed=sum(r["completion_changed"] for r in rows),
                           failure_changed=sum(r["failure_changed"] for r in rows),
                           debug_examples=len(cases), training=False, action_release=False)
    return rec.path


if __name__ == "__main__":
    print(run())
