"""A1 targeted six-DOF factorial replay with fixed targets and axial gains."""
import argparse
from concurrent.futures import ProcessPoolExecutor
from copy import deepcopy
from functools import lru_cache
from hashlib import sha256
from itertools import product
import numpy as np

from assembly_lab.studies import table
from assembly_lab.v7_height import scene,disturbance
from assembly_lab.physics import Simulation
from assembly_lab import v7_contact as base
from .v70_boundary import trace,score,sections
from .v70_confusion import read, OUT as D12

OUT = D12.parent/"capture"


def targets():
    cases = []
    rows = [r for r in read(D12/"pressure.csv") if r["bevel"]=="1"]
    initial = scene(18,30).parts[3]
    for k,r in enumerate(rows,1):
        if (r["gap"]!="3" or k>5) and r["result"]!="timeout":
            continue
        az = np.radians(float(r["az"]))
        delta = 3*float(r["fraction"])*np.array([np.cos(az),np.sin(az)])-initial.pos[:2]
        cases.append(dict(key=f"s{k:02d}",parent=18,height=30,group=r["result"],gap=int(r["gap"]),
                          dx=delta[0],dy=delta[1],turn=float(r["angle"])-initial.angles[2]))
    seen = set()
    for r in read(D12.parent/"height/flat/summary.csv"):
        key = (r["parent"],r["height"],r["goal"])
        if r["reason"]!="rim" or key in seen:
            continue
        seen.add(key)
        cases.append(dict(key="f"+"_".join(key),parent=int(r["parent"]),height=int(r["height"]),
                          group="rim",gap=3,**{k:float(r[k]) for k in ("dx","dy","turn")}))
    if len(cases)!=46 or len(seen)!=23:
        raise ValueError("incomplete cohorts")
    return cases


@lru_cache(maxsize=6)
def probe(i,h,bevel,mu,tau,gap):
    design = scene(i,h,"H20 分段" if h==20 else "原轨迹")
    design.parts[1].size = (110,130,gap,20,bevel)
    design.contact_ms = tau
    for p in design.parts:
        p.friction = mu
    sim = Simulation(design,3)
    noise = disturbance(2*i+1)
    stop = base.probe(sim,noise)
    return sim,stop,noise,sections(design)


def pair(args, *, gate_off=False):
    case,bevel,mu,tau = args
    i,h = case["parent"],case["height"]
    gap = case["gap"]
    parent,stop,noise,parts = probe(i,h,bevel,mu,tau,gap)
    prefix = trace(parent)
    onset = len(prefix)-1
    rows = []
    for kp in (4,1):
        sim = deepcopy(parent)
        drive = sim.drives[3]
        if drive.k!=4000:
            raise ValueError("unexpected reference gain")
        if kp!=4:
            drive.k = np.array([kp*1000.,kp*1000.,drive.k])
        lateral = case["group"]!="rim" and not gate_off
        descent = [(r[0],r[3]) for r in sim.design.parts[3].trajectory]
        reason = stop or base.follow(sim,np.array([case["dx"],case["dy"]]),-case["turn"],
                                     2,noise,descent,align_flat=True,lateral=lateral,lateral_mu=.18)
        raw = trace(sim)
        np.testing.assert_array_equal(prefix,raw[:onset+1])
        release = round(sim.design.parts[3].release_s/base.DT)
        stats = score(raw,release,parts)
        if reason and reason!=stats["result"]:
            raise ValueError((reason,stats))
        end = release or len(raw)-1
        f = raw[end-299:end+1,-1]
        excess = None
        if reason=="timeout":
            ix = np.arange(end-300,end+1,20)[:,None]-2-np.arange(0,20,2)
            measured = raw[ix,8:11]+noise[ix,:3]
            excess = max(np.median(np.linalg.norm(measured[:,:,:2],axis=2)-.18*measured[:,:,2],axis=1))
        record = dict(**case,bevel=bevel,mu=mu,tau=tau,kp=kp,fork=onset,probe_stop=stop,
                      prefix=sha256(prefix.tobytes()).hexdigest(),sha256=sha256(raw.tobytes()).hexdigest(),
                      seated=stats["result"] in ("ok","rim","post"),precise=stats["result"]=="ok",
                      min_support=min(f),max_excess=excess,**stats)
        rows.append(record)
        if not gate_off and case["key"] in ("s06","s01") and mu==.18 and bevel==1:
            np.savez_compressed(OUT/f'{case["key"]}_k{kp}_t{tau}.npz',raw=raw)
    return rows


if __name__=="__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--workers",type=int,default=8)
    parser.add_argument("--sensitivity",action="store_true")
    args = parser.parse_args()
    cases = targets()
    jobs = (product(cases,[1],[.18],[2,4]) if args.sensitivity else
            ((c,b,m,3) for b,m,c in product([1,0,2],[.18,.05,.30],cases)))
    with ProcessPoolExecutor(args.workers) as pool:
        result = []
        for k,rows in enumerate(pool.map(pair,jobs),1):
            result.extend(rows)
            if k%20==0:
                print(k,flush=True)
    table(OUT/("sensitivity.csv" if args.sensitivity else "factorial.csv"),result)
    print(len(result),"branches")
