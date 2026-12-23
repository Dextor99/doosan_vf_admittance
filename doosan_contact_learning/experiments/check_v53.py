"""Read-only cross-check of V5.3 source tables, commands and independent endpoints."""
import argparse
import csv
import json
from pathlib import Path

import numpy as np

from . import branch, episode, free_advance_v53 as a1
from .identify import checked
from .records import ROOT

REVIEW = ROOT/"outputs/review_v53/20261223T022944_717785Z_b4ac8cf3cc06"
TRIAL = ROOT/"outputs/free_advance_v53/20261223T023241_089020Z_e3bccd275622"


def verify(path, stage):
    meta = json.loads((path/"manifest.json").read_bytes())
    if meta["stage"]!=stage or meta["status"]!="completed":
        raise ValueError("unexpected stage or incomplete run")
    for name,digest in meta["artifact_sha256"].items():
        checked(path/name,digest)


def read(path):
    with path.open(newline="") as f:
        return list(csv.DictReader(f))


def audit_support(path):
    verify(path,"review_v53")
    families = read(path/"families.csv")
    rows = read(path/"constraints.csv")
    frames = read(path/"frames.csv")
    if (len(families)!=294 or len({r["group"] for r in families})!=294 or len(frames)!=555
            or len(rows)!=30 or len(read(path/"flow.csv"))!=15):
        raise ValueError("development denominators changed")
    groups = {r["group"] for r in frames if r["empty"]=="True"}
    if len(groups)!=15 or {(r["group"],r["action"]) for r in rows}!={
            (g,k) for g in groups for k in ("advance_1_zero","retreat")}:
        raise ValueError("unpaired empty decisions")
    for row in rows:
        total = sum(float(row[k+"_n"]) for k in ("nominal","residual","geometry","peak"))
        np.testing.assert_allclose(total+float(row["resistance_max_n"]),float(row["limit_n"]),atol=1e-12,rtol=0)
        if row["physical_violation"]!="unknown" or row["executed"]!="False":
            raise ValueError("unsupported label")
    table = read(path/"support.csv")
    if len(table)!=84:
        raise ValueError("missing strata")
    for row in table:
        ids = {r["group"] for r in families if r["band"]==row["band"] and r["role"]==row["role"]
               and row["mode"] in r["modes"].split("|")}
        if len(ids)!=int(row["families"]):
            raise ValueError("support mismatch")
    print("294 家族，555 决定，15 个空集，30 个拒绝动作，84 个分层均已核对。")


def audit_trial(path):
    verify(path,"free_advance_v53")
    eps, ds = read(path/"episodes.csv"),read(path/"decisions.csv")
    template = next(episode.cases(json.loads(episode.CONFIG.read_bytes())))
    expected = {(f"free_dev_{531000+i}",m) for i in range(4) for m in ("B2","A1")}
    if len(eps)!=8 or {(e["group"],e["method"]) for e in eps}!=expected:
        raise ValueError("missing starts")
    count = 0
    for e in eps:
        name = e["episode"]
        folder = path/e["group"]
        fixture = json.loads((folder/"fixture.json").read_bytes())
        prefix = np.load(folder/"trace.npy")[:branch.START+1]
        raw = np.load(path/(name+".npy")).reshape(-1,401,len(branch.COLUMNS))
        rows = [r for r in ds if r["episode"]==name]
        count += len(rows)
        views = json.loads((path/(name+".json")).read_bytes())
        if (len(raw)!=int(e["executed"]) or len(raw)!=sum(bool(r["executed"]) for r in rows)
                or any(r["exit"] for r in rows[:-1]) or (rows and rows[-1]["exit"]!=e["exit"])):
            raise ValueError("termination mismatch")
        for i,(r,v) in enumerate(zip(rows,views,strict=True)):
            if int(r["step"])!=branch.START+i*branch.STEPS or int(r["index"])!=i:
                raise ValueError("clock mismatch")
            if e["method"]=="A1":
                cmd,reason = a1.free_choice(v,template.context)
                if (cmd.action_id if cmd else "")!=r["choice"] or (not cmd and r["exit"]!=reason):
                    raise ValueError("choice mismatch")
                if r["executed"]:
                    prev = raw[i-1,-1,7:10] if i else prefix[-2,4:7]
                    shift = branch.FRAME.vector_to_world(cmd.delta[:3])
                    np.testing.assert_allclose(raw[i,-1,7:10],prev+shift,rtol=0,atol=1e-12)
            if r["executed"] and (r["choice"]!=r["executed"] or float(r["compute_ms"])>=50):
                raise ValueError("late or wrong execution")
        xyz,pen = prefix[:,1:4],prefix[:,7]
        if len(raw):
            trace = np.vstack([*raw[:,:-1],raw[-1,-1:]])
            np.testing.assert_array_equal(trace[:,0],np.arange(branch.START,branch.START+len(trace)))
            xyz = np.vstack((xyz[:-1],trace[:,4:7]))
            pen = np.r_[pen[:-1],trace[:,3]]
        score = episode.endpoints.peg(xyz,pen,fixture,template.endpoint,branch.DT)
        for k in ("final_depth_m","final_hold_s","ph","current"):
            np.testing.assert_allclose(score[k],float(e[k]),rtol=0,atol=1e-12)
        if (e["qualified"]=="True")!=(score["completed"] and e["exit"]=="completed"):
            raise ValueError("completion mismatch")
    if count!=len(ds):
        raise ValueError("orphan decisions")
    print(f"{len(eps)} 回合，{len(ds)} 决定，实发命令、独立插深与保持已核对。")


if __name__=="__main__":
    p = argparse.ArgumentParser()
    p.add_argument("--review",type=Path,default=REVIEW)
    p.add_argument("--trial",type=Path,default=TRIAL)
    args = p.parse_args()
    audit_support(args.review)
    audit_trial(args.trial)
