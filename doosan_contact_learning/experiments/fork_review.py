"""Audit paired fork endpoints and compare fixed actions against causal rules."""
from collections import defaultdict
from hashlib import sha256
from itertools import combinations
from pathlib import Path
import argparse
import json
import numpy as np
from .records import ROOT,record_run
from .check_v53 import read,verify
from .route_b_fork import CONFIG,design
from .peg_dual import save

SOURCE = ROOT/"outputs/route_b_fork/20261223T062326_820077Z_2d3daced2135"
MENU = dict(P=("maintain","minus","plus","unload"),S=("maintain","ease","press"),
            I=("maintain","minus","plus"))


def rules(task,v):
    if task=="P":
        return dict(vision="minus" if v["xy"][0]>0 else "plus",feedback="admittance")
    if task=="I":
        return dict(vision=min(MENU["I"],key=lambda k:abs(v["yaw"]+{"maintain":0,"plus":.03,"minus":-.03}[k])))
    f = [-w["wrench"][2] for w in v["wrist"]["values"]]
    def adjust(x):
        return "ease" if x>.33 else "press" if x<.27 else "maintain"
    return dict(vision="maintain",current=adjust(f[-1]),history=adjust(np.mean(f)))


def comparisons(rows):
    pairs = []
    for a,b in combinations(rows,2):
        both = rows[a]["first_ok"]=="True" and rows[b]["first_ok"]=="True"
        diff = int(rows[a]["completed"]=="True")-int(rows[b]["completed"]=="True")
        p = float(rows[a]["p1"])-float(rows[b]["p1"])
        pairs.append(dict(a=a,b=b,both=both,diff=diff,dp=p,reversal=both and p*diff < -1e-12))
    return pairs


def audit(src):
    verify(src,"route_b_fork")
    cfg = json.loads((src/"config.json").read_bytes())
    jobs = list(design(cfg))
    if jobs!=json.loads((src/"design.json").read_bytes()):
        raise ValueError("design drift")
    groups = defaultdict(dict)
    for row in read(src/"branches.csv"):
        d = groups[row["name"]]
        if row["action"] in d or any(row[k] not in ("True","False") for k in ("completed","first_ok")):
            raise ValueError("incomplete or duplicate outcome")
        d[row["action"]] = row
    if set(groups)!={j["name"] for j in jobs}:
        raise ValueError("missing parent")
    parents,pairs = [],[]
    for job in jobs:
        name,task = job["name"],job["task"]
        rows = groups[name]
        if set(rows)!=set(MENU[task])|({"admittance"} if task=="P" else set()):
            raise ValueError("menu mismatch")
        path = src/name
        v = json.loads((path/"visible.json").read_bytes())
        chosen = rules(task,v)
        prefixes = set()
        for action,row in rows.items():
            with np.load(path/(action+".npz")) as data:
                tr = data["trace"]
            k = int(row["fork"])
            digest = sha256(tr[:k].tobytes()).hexdigest()
            if digest!=row["prefix"] or len(tr)<=k:
                raise ValueError("invalid prefix")
            prefixes.add(digest)
            if task=="I":
                off = tr[:,19]>0
                if not off[2480:].all() or off[:2480].any() or len(tr)!=2961 or tr[off,8:12].any():
                    raise ValueError("release timing or drive")
                if row["completed"]=="True" and (row["held"]!="True" or float(row["release_s"])<.1):
                    raise ValueError("invalid release")
            if task=="S" and (max(v["wrist"]["relative_s"])>-.002 or v["vision"]["age_s"]<.004):
                raise ValueError("future signal")
            if task!="S" and (v["vision_step"]>=k or max(v["sample_steps"])>=k):
                raise ValueError("future signal")
            if task=="P":
                np.testing.assert_array_equal(tr[v["sample_steps"],15:21],v["wrench"])
        if len(prefixes)!=1:
            raise ValueError("unpaired state")
        subset = {a:rows[a] for a in MENU[task]}
        table = comparisons(subset)
        pairs.extend(dict(**job,**p) for p in table)
        parents.append(dict(**job,split=any(p["both"] and p["diff"] for p in table),
                            reversal=any(p["reversal"] for p in table),
                            successful="|".join(a for a,r in subset.items() if r["completed"]=="True"),
                            **chosen))
    summary = []
    conflicts = []
    for task,menu in MENU.items():
        sub = [p for p in parents if p["task"]==task]
        def passed(p,a):
            return groups[p["name"]][a]["completed"]=="True"
        fixed = max(menu,key=lambda a:sum(passed(p,a) for p in sub if not p["rep"]))
        for rep in (0,1):
            part = [p for p in sub if p["rep"]==rep]
            scores = {key:sum(passed(p,p[key]) for p in part) for key in
                      ("vision","current","history","feedback") if key in part[0]}
            summary.append(dict(task=task,rep=rep,parents=len(part),fixed_action=fixed,
                                fixed=sum(passed(p,fixed) for p in part),
                                oracle=sum(bool(p["successful"]) for p in part),
                                split=sum(p["split"] for p in part),reversal=sum(p["reversal"] for p in part),**scores))
        for a,b in combinations(menu,2):
            for level in (0,1):
                relevant = [p for p in pairs if p["task"]==task and p["level"]==level and (p["a"],p["b"])==(a,b)]
                signs = {(p["sign"],p["rep"]):p["diff"] if p["both"] else 0 for p in relevant}
                conflict = all(signs[-1,i]*signs[1,i]==-1 for i in (0,1)) and signs[1,0]==signs[1,1]
                conflicts.append(dict(task=task,level=level,a=a,b=b,replicated=conflict))
    return dict(parents=parents,pairs=pairs,conflicts=conflicts,summary_table=summary)


def run(src):
    with record_run("fork_review",CONFIG) as rec:
        tables = audit(src)
        for name,rows in tables.items():
            save(rec.path/(name+".csv"),rows)
        rec.summary.update(source=str(src),parents=len(tables["parents"]),training=False,action_release=False)
    print(rec.path)


if __name__=="__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--source",type=Path,default=SOURCE)
    run(parser.parse_args().source.resolve())
