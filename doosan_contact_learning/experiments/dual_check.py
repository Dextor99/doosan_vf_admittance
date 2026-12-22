"""Recompute dual labels, compare grids on fitting parents only and replay fresh runs."""
import argparse
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
import csv
import json
from pathlib import Path

import numpy as np

from .peg_dual import STAGES, W, collect_one, labels, save
from .records import _sha256, record_run
from .split import partition


def index_csv(path, fields):
    with path.open(encoding="utf-8") as stream:
        rows = {}
        for r in csv.DictReader(stream):
            key = tuple(r[k] for k in fields)
            if key in rows:
                raise ValueError(f"duplicate {path.name} {key}")
            rows[key] = r
    return rows


def verify(path):
    meta = json.loads((path/"manifest.json").read_bytes())
    if meta["stage"] != "peg_dual" or meta["status"] != "completed":
        raise ValueError("need completed extension")
    for name, value in meta["artifact_sha256"].items():
        if _sha256(path/name) != value:
            raise ValueError(f"changed archive {name}")
    if json.loads((path/"summary.json").read_bytes())["plan_only"]:
        raise ValueError("preflight only")
    return meta


def validate(path, cfg):
    plan = json.loads((path/"plan.json").read_bytes())
    split = json.loads((path/"split.json").read_bytes())
    assignments, conflicts = partition(plan)
    if (conflicts or assignments != split["assignments"]
            or _sha256(path/"plan.json") != split["input_sha256"]):
        raise ValueError("invalid frozen plan")
    groups = {r["episode_id"]:r for r in assignments}
    if len({r["group_id"] for r in assignments}) != len(assignments):
        raise ValueError("merged groups")
    rows = index_csv(path/"trajectory_manifest.csv", ["episode_id","variant"])
    targets = index_csv(path/"targets.csv", ["episode_id","variant","ms"])
    expected = {(eid,f"{p}_{round(dt*1e6)}") for eid in groups
                for p in cfg["profiles"] for dt in cfg["time_steps_s"]}
    if set(rows) != expected:
        raise ValueError("missing or extra trajectory")
    n = 0
    for (eid,variant), row in rows.items():
        folder = path/variant/eid
        if any(row[k] != groups[eid][k] for k in ("group_id","split_role")):
            raise ValueError("role mismatch")
        if row["status"] != "ok":
            continue
        dt = float(row["dt_s"])
        start, stride = round(.3/dt), round(.02/dt)
        trace = np.load(folder/"trace.npy")
        contact = np.load(folder/"contacts.npy")[start:,0]>0
        zero = np.load(folder/"zero.npy")
        raw = trace[start:,-6:]
        recomputed = labels(raw,zero,stride,dt,contact)
        for item in recomputed:
            r = targets[eid,variant,str(item["ms"])]
            if (any(r[k] != row[k] for k in ("group_id","split_role"))
                    or any(float(r[k]) != v for k,v in item.items())):
                raise ValueError(f"invalid target {eid} {variant}")
            n += 1
        np.testing.assert_allclose(np.sum([[r["impulse_"+k] for k in W] for r in recomputed],axis=0),
                                   raw[:-1].sum(axis=0)*dt,rtol=1e-10,atol=1e-12)
    if n != len(targets):
        raise ValueError("orphan target")
    return plan["episodes"],groups,rows,targets


def comparisons(parents, profiles, rows, targets):
    result = []
    for parent in parents:
        if parent["locked_role"] != "model_fit" or parent["action"] == "zero":
            continue
        eid = parent["episode_id"]
        for profile in profiles:
            variants = [profile+"_500",profile+"_250"]
            if any(rows[eid,v]["status"] != "ok" for v in variants):
                continue
            for ms in range(20,101,20):
                coarse,fine = [targets[eid,v,str(ms)] for v in variants]
                for block,keys in (("force",W[:3]),("moment",W[3:])):
                    r = dict(episode_id=eid,stage=parent["planned_stage"],profile=profile,
                             ms=ms,block=block,action=parent["action"],
                             switch=int(any(int(x["switches"]) for x in (coarse,fine))))
                    for label in ("point","mean"):
                        a,b = [np.array([float(x[label+"_"+k])-float(x["zero_"+label+"_"+k])
                                         for k in keys]) for x in (coarse,fine)]
                        r[label+"_effect"] = np.linalg.norm(b)
                        r[label+"_gap"] = np.linalg.norm(a-b)
                    result.append(r)
    return result


def summary(pairs,profiles):
    data = []
    for p in profiles:
        for stage in STAGES:
            for block in ("force","moment"):
                part = [x for x in pairs if (x["profile"],x["stage"],x["block"])==(p,stage,block)]
                for ms in (0,20,40,60,80,100):
                    sub = [r for r in part if not ms or r["ms"]==ms]
                    if not sub:
                        continue
                    data.append(dict(profile=p,stage=stage,block=block,ms=ms,
                        parents=len({r["episode_id"] for r in sub}),windows=len(sub),
                        switching_windows=sum(r["switch"] for r in sub),
                        **{k:np.sqrt(np.mean([r[k]**2 for r in sub]))
                           for k in ("point_effect","point_gap","mean_effect","mean_gap")}))
    return data


def run(path):
    meta = verify(path)
    with record_run("dual_check",path/"config.json") as rec:
        cfg = rec.parameters
        parents,groups,rows,targets = validate(path,cfg)
        pairs = comparisons(parents,cfg["profiles"],rows,targets)
        save(rec.path/"paired.csv",pairs)
        save(rec.path/"grid_rms.csv",summary(pairs,cfg["profiles"]))
        jobs = []
        for stage in STAGES:
            r = next(p for p in parents if p["planned_stage"] == stage
                     and p["locked_role"] == "model_fit" and p["action"] != "zero")
            for profile in cfg["profiles"]:
                for dt in cfg["time_steps_s"]:
                    jobs.append((cfg,r,groups[r["episode_id"]],profile,dt,rec.path,True))
        with ProcessPoolExecutor(max_workers=6) as pool:
            for row,_ in pool.map(collect_one,jobs):
                folder = Path(row["variant"])/row["episode_id"]
                for f in ("model.xml","trace.npy","contacts.npy","zero.npy","sensors.json","visible.json"):
                    if _sha256(rec.path/folder/f) != _sha256(path/folder/f):
                        raise ValueError(f"fresh run differs {folder}/{f}")
        rec.summary.update(source=meta["run_id"],source_sha256=_sha256(path/"manifest.json"),
            statuses=dict(Counter(r["status"] for r in rows.values())), fresh_runs=len(jobs),
            parents=len(groups), targets=len(targets), analysis_role="model_fit")
    return rec.path


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source",type=Path)
    print(run(parser.parse_args().source))
