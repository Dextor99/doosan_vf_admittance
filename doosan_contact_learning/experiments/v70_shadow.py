"""D15 isolated no-output replay and fault injection, no robot interface."""
from collections import Counter
from copy import deepcopy
from hashlib import sha256
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import numpy as np
from assembly_lab.studies import table
from .v70_confusion import read
from .v70_readiness import args_for,S4,CASES,CHANNELS

OUT = S4.parent/"shadow"
FAULTS = dict(drop="missing",age="stale",axes="coordinates",skew="clock",outside="outside",
              queue="queue",force="load",future="clock",invalid="invalid",extra="schema")


def observation(i,h):
    with np.load(S4/f"p{i}_h{h}.npz") as f:
        _,_,frame,w,p,_,arrival,now = args_for(i,h,f["prefix"])
    return dict(now=now,capture=now-60,arrival=arrival,clock_offset=0,
                ticks=list(range(now-102,now,20)),height=h,axes="fixture_xyz_mm_yaw_deg",
                frame=frame.tolist(),wrench=w.tolist(),poses=p.tolist())


def mutate(packet,name):
    x = deepcopy(packet)
    if name=="drop":
        x["frame"] = None
    elif name=="age":
        x["capture"] -= 1
    elif name=="axes":
        x["axes"] = "camera_m_rad"
    elif name=="skew":
        x["clock_offset"] = 1
    elif name=="outside":
        x["frame"][0] = 20
    elif name=="queue":
        x["ticks"][-1] += 1
    elif name=="force":
        x["wrench"][-1][0] = 13
    elif name=="future":
        x["arrival"] += 1
    elif name=="invalid":
        x["poses"][1] = []
    elif name=="extra":
        x["unexpected_field"] = 0
    elif name!="base":
        raise ValueError(name)
    return x


def worker(lines):
    code = ("import runpy,sys;sys.path.insert(0,sys.argv[1]);"
            "runpy.run_module('policy.v70_shadow',run_name='__main__')")
    with tempfile.TemporaryDirectory() as work:
        result = subprocess.run([sys.executable,"-I","-B","-c",code,str(Path(__file__).resolve().parents[1])],
                                cwd=work,input=lines,capture_output=True,check=True,text=True,timeout=60)
    return [json.loads(line) for line in result.stdout.splitlines()]


def main():
    inputs,keys = [],[]
    for i,h in CASES:
        packet = observation(i,h)
        for fault in ("base",*FAULTS):
            line = json.dumps(mutate(packet,fault),allow_nan=False,separators=(",",":"))
            inputs.append(line)
            keys.append(dict(line=len(inputs),parent=i,height=h,fault=fault,tick=packet["now"],
                             digest=sha256(line.encode()).hexdigest()))
    stream = "\n".join(inputs)+"\n"
    outputs = worker(stream)
    reference = {(int(r["parent"]),int(r["height"])):r["goal"] for r in read(S4/"results.csv")
                 if r["mode"]=="C" and r["mask"]=="full"}
    records = []
    for meta,out in zip(keys,outputs,strict=True):
        fault = meta["fault"]
        if fault=="base":
            goal = reference[meta["parent"],meta["height"]]
            good = (out["goal"]==int(goal) and out["status"]=="candidate" if goal else
                    out==dict(status="reject",reason="no_candidate",goal=None))
        else:
            good = out==dict(status="reject",reason=FAULTS[fault],goal=None)
        if not good:
            raise ValueError((meta,out))
        records.append(dict(**meta,**out))
    (OUT/"inputs.jsonl").write_text(stream)
    table(OUT/"events.csv",records)
    table(OUT/"measurements.csv",[dict(source=p.name,**r) for p in CHANNELS for r in read(p)])
    print("normal",Counter(r["status"] for r in records if r["fault"]=="base"))
    print("faults",Counter(r["reason"] for r in records if r["fault"]!="base"))


if __name__=="__main__":
    main()
