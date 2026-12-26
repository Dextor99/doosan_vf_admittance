"""D14 planning audit and measured development costs. No holdout execution."""
from collections import Counter, defaultdict
from copy import deepcopy
from hashlib import sha256
from time import perf_counter
from pathlib import Path
import argparse
import json
import platform
import os
import numpy as np
import scipy
import mujoco

from assembly_lab.studies import table
from .v70_ablation import (OUT as S4, CASES, scene, Simulation, trace, base, disturbance,
                           inputs, camera_at, select, ACTIONS, sections, score)
from .v70_confusion import read

OUT = S4.parent/"readiness"
KIT = S4.parents[1]/"Doosan_V70_Kit"
SLOTS = KIT/"simulation_slots.jsonl"
PILOT = KIT/"pilot_36.jsonl"
CHANNELS = [S4.parents[2]/"fixture_measurements.csv",
            S4.parents[2]/"V60/work/field_pilot/D_channels.csv"]
METHODS = dict(dev={"B4-A","V7"},holdout={"B1","B2","B3","B4-R","B4-A","B5-N","V7","H"},
               mechanism_subset={"J_neutral","J_minus_V","J_minus_W"})
DEV = dict(D=12,rectangle=12,hexagon=12,circle=6,cut_rectangle=0)


def lines(path):
    return [json.loads(x) for x in path.read_text(encoding="utf-8-sig").splitlines()]


def validate(rows):
    if sorted(r["slot"] for r in rows)!=list(range(1,3835)):
        raise ValueError("slot ids")
    groups = defaultdict(list)
    parents = defaultdict(set)
    identities,owners = {},{}
    for r in rows:
        stage,p,shape,d = (r[k] for k in ("stage","parent_id","shape","disturbance_index"))
        if (not p or shape not in DEV or stage not in METHODS or r["status"]!="planned"
                or d not in ((1,2,3) if stage=="holdout" else (1,))):
            raise ValueError("unexpected slot")
        groups[stage,p,d].append(r["method"])
        parents[shape,stage].add(p)
        identity = r["physical_input_id"]
        if identity is not None and (not isinstance(identity,str) or not identity.strip()
                                      or identity!=identity.strip()):
            raise ValueError("physical identity")
        if identities.setdefault(p,(shape,identity))!=(shape,identity):
            raise ValueError("parent assignment")
        if identity and owners.setdefault(identity,p)!=p:
            raise ValueError("physical parent reused")
    for shape,n in DEV.items():
        dev,hold,mech = (parents[shape,k] for k in METHODS)
        if len(dev)!=n or len(hold)!=30 or len(mech)!=10 or not mech<=hold or dev&hold:
            raise ValueError("partition")
        for stage in METHODS:
            for p in parents[shape,stage]:
                for d in ((1,2,3) if stage=="holdout" else (1,)):
                    if Counter(groups[stage,p,d])!=Counter(METHODS[stage]):
                        raise ValueError("unpaired methods")
    return dict(slots=len(rows),parents=len(identities),assigned=len(owners),
                stage_counts=dict(Counter(r["stage"] for r in rows)),
                missing_physical_rows=sum(r["physical_input_id"] is None for r in rows))


LINEAGE = ("family","seed_root","grip_batch","trajectory_source")


def check_lineage(plan, entries):
    """Check supplied provenance before freezing. No identities are invented."""
    expected = {r["parent_id"]:("dev" if r["stage"]=="dev" else "holdout",
                                r["physical_input_id"]) for r in plan}
    seen,owners = set(),{}
    for row in entries:
        part,p = row["partition"],row["parent_id"]
        actual = row["physical_input_id"]
        if not p or p in seen or not actual or not actual.strip():
            raise ValueError("missing or duplicate parent")
        if part=="calibration":
            if p in expected:
                raise ValueError("calibration parent overlaps plan")
        elif p not in expected or expected[p]!=(part,actual):
            raise ValueError("unmatched physical parent")
        seen.add(p)
        for name in (*LINEAGE,"physical_input_id"):
            x = row[name]
            if (not isinstance(x,str) or not x.strip() or x.strip()!=x
                    or owners.setdefault((name,x),part)!=part):
                raise ValueError(f"missing or shared {name}")
    if expected.keys()-seen or not seen-expected.keys():
        raise ValueError("complete assignments and separate calibration required")


def lineage_template(plan):
    output = {}
    for r in plan:
        p = r["parent_id"]
        output[p] = dict(partition="dev" if r["stage"]=="dev" else "holdout",
                         parent_id=p,physical_input_id=r["physical_input_id"],**dict.fromkeys(LINEAGE))
    table(OUT/"lineage_template.csv",list(output.values()))


def audit(manifest=None,binding=None):
    rows = lines(Path(manifest) if manifest else SLOTS)
    plan = validate(rows)
    if manifest or binding:
        if not manifest or not binding:
            raise ValueError("supply both --manifest and --binding")
        check_lineage(rows,read(Path(binding)))
        print("consistent declared lineage, independent review still required")
        return
    lineage_template(rows)
    pilot = lines(PILOT)
    if len(pilot)!=36 or any(r["status"]!="planned" or any(r[k] is not None for k in
                             ("Y","log_ref","measurement_ref")) for r in pilot):
        raise ValueError("pilot template changed")
    channels = [read(path) for path in CHANNELS]
    report = dict(plan=plan,pilot_planned=len(pilot),verified_resolution=[
        dict(path=p.name,verified=sum(bool(r["verified_resolution"].strip()) for r in rows),
             total=len(rows)) for p,rows in zip(CHANNELS,channels)],
        freeze=False,source_sha256={p.name:sha256(p.read_bytes()).hexdigest()
                                  for p in [SLOTS,PILOT,*CHANNELS,KIT/"freeze_template.json"]})
    (OUT/"inventory.json").write_text(json.dumps(report,indent=2)+"\n")
    print(report["plan"],report["verified_resolution"])


def args_for(i,h,prefix):
    fork = len(prefix)-1
    ticks = fork+np.arange(-102,0,20)
    return ("full",inputs(i)[1],camera_at(i,prefix[fork-60]),
            prefix[ticks,8:14]+disturbance(2*i+1)[ticks],prefix[ticks,3:8],h,fork,fork)


def cost():
    timings = []
    for i,h in CASES:
        with np.load(S4/f"p{i}_h{h}.npz") as f:
            args = args_for(i,h,f["prefix"])
        select(*args)
        for k in range(10):
            start = perf_counter()
            select(*args)
            timings.append(dict(parent=i,height=h,repeat=k,ms=1000*(perf_counter()-start)))
    table(OUT/"decision.csv",timings)
    times = np.array([r["ms"] for r in timings])
    print("p50 p95 p99 max ms",np.percentile(times,[50,95,99,100]),">10ms",sum(times>10))
    old = read(S4/"results.csv")
    records = []
    for k in range(10):
        i,h = 32+k,(20,30,40)[k%3]
        ref = next(r for r in old if (r["parent"],r["height"],r["mode"],r["mask"])==
                   (str(i),str(h),"A","full"))
        start = perf_counter()
        design = scene(i,h,"H20 分段" if h==20 else "原轨迹")
        sim = Simulation(design,3)
        noise = disturbance(2*i+1)
        if base.probe(sim,noise):
            raise ValueError("unexpected stop")
        parent = trace(sim)
        goal = select(*args_for(i,h,parent))[0]["A"]
        action = ACTIONS[goal]
        descent = [(r[0],r[3]) for r in design.parts[3].trajectory]
        branch = deepcopy(sim)
        base.follow(branch,action[:2],-action[2],2,noise,descent,align_flat=True,lateral=True)
        raw = trace(branch)
        result = score(raw,round(branch.design.parts[3].release_s/base.DT),sections(design))
        wall = perf_counter()-start
        digest = sha256(raw.tobytes()).hexdigest()
        if (goal,digest,result["result"])!=(int(ref["goal"]),ref["sha256"],ref["result"]):
            raise ValueError("rerun mismatch")
        records.append(dict(parent=i,height=h,goal=goal,sim_s=raw[-1,0],wall_s=wall,
                            bytes=raw.nbytes,digest=digest))
    table(OUT/"cost.csv",records)
    mean = np.mean([r["wall_s"] for r in records])
    print("mean seconds",mean,"3600 serial hours",mean,"raw GB",sum(r["bytes"] for r in records)*360/1e9)
    print(platform.platform(),platform.python_version(),np.__version__,scipy.__version__,mujoco.__version__,
          "OpenBLAS threads",os.environ.get("OPENBLAS_NUM_THREADS"))


if __name__=="__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--cost",action="store_true")
    parser.add_argument("--manifest")
    parser.add_argument("--binding")
    args = parser.parse_args()
    audit(args.manifest,args.binding)
    if args.cost:
        cost()
