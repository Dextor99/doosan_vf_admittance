"""Paired trajectory audit, exact tests, and zero-integration threshold replay."""
import argparse
from collections import defaultdict
from hashlib import sha256
import json
import time

import numpy as np
from scipy.stats import binomtest

from .a2_geometry import Fixture, endpoints, tolerance
from .a4_evidence import group, write_csv
from .a4_protocol import ENDPOINTS
from .a5_protocol import read
from .a6_evidence import load
from .a6_set_carving import Vision, initial
from .continuous_fusion import Piece, TINY, lp, yaw_support
from .s1_final_policy import solve, tier as gate
from .s1_final_archive import digest, replay, SCORE
from .s1_final_geometry import cad, probability
from .s1_final_run import OUT as FINAL_OUT
from .s1_boundary_run import (BLIND, G4, LABEL, LOCAL, M4, METHODS, OUT, PG,
                              RIGID, SEED, SIMPLE, SINGLES, SPECS, checksum, initial_pose,
                              jobs, key, scalar, setup)

NAMES = tuple(LABEL.get(m,m) for m in METHODS)
BASES = NAMES[:3]
OUTCOMES = (*ENDPOINTS,"load")
TAUS = (.4,.45,.50,.55,.60)
SHARED = ("suite","subgroup","shape","c_out_mm","bevel","radius","angle",
          "camera_x","camera_y","camera_yaw","pose_hash","prefix","noise_hash","phi_funnel")
PATH = (*SCORE,"action","probes","probe_count","load")


def geometry():
    cells = {}
    for g,(_,name,c,r,h,_) in SPECS.items():
        f = Fixture(name,None,c)
        p,n,b = cad(f)
        rhs = b-tolerance(c)-yaw_support(p,n,np.array([-h]),np.array([h]))[0]
        signed = lp([0.,0.,-1.],np.c_[n,np.ones(len(n))],rhs)[2]
        cells[g] = dict(max_radius_mm=np.linalg.norm(p,axis=1).max(),
                        centered_signed_lp_mm=signed, scalar=scalar(c,1.,r),
                        phi_funnel=probability(f,1.,r,h),
                        phi_fine=probability(f,1.,r,h,step=.0625))
    return cells


def pack(job, raw):
    """Verify stored hashes against a reconstructed prefix; never rerun contact."""
    sim,noise,v=setup(job)
    if (raw["case"]!=key(job) or checksum(sim)!=raw["prefix"] or
            digest(noise)!=raw["noise"] or v.camera!=tuple(raw["camera"])):
        raise ValueError("prefix, camera or noise")
    plan=raw["routes"]
    runs, sources=raw["runs"],raw["source"]
    if set(runs)!=set(sources.values()) or set(sources)!=set(METHODS):
        raise ValueError("unused or missing trajectory")
    for m in METHODS:
        src=sources[m]
        r=runs[src]
        tier=plan[m]["tier"] if m in plan else SINGLES.index(m)+1
        decision="phase_II" if tier==1 and m in (PG,RIGID) else r["decision"]
        row=dict(case=key(job),suite=SPECS[job[0]][0],subgroup=job[0],
                 shape=v.fixture.name,c_out_mm=v.fixture.outer,c_in_mm=None,
                 bevel=v.bevel,radius=v.radius,angle=v.yaw_error,
                 camera_x=v.camera[0],camera_y=v.camera[1],camera_yaw=v.camera[2],
                 pose_hash=digest(initial_pose(job)),prefix=raw["prefix"],noise_hash=raw["noise"],
                 phi_funnel=plan[PG]["p_hit"],method=LABEL.get(m,m),tier=tier,
                 margin=plan.get(m,{}).get("margin"),source=LABEL.get(src,src),
                 decision=decision,probe_count=len(r["probes"]),
                 action=json.dumps(r["action"],separators=(",",":")),
                 probes=json.dumps(r["probes"],separators=(",",":")),
                 load=r["stop"]=="load",**{k:r.get(k) for k in SCORE})
        row["stop"]=row["stop"] or None
        if m in (RIGID,PG):
            first=r["probes"][0][:3] if r["probes"] else r["action"]
            if first!=plan[m]["first"]:
                raise ValueError("first command")
        yield row


def check_case(job, cell, full):
    if set(cell)!=set(NAMES) or len(group(cell.values(),*SHARED))!=1:
        raise ValueError("incomplete pair or inconsistent observation")
    a=cell[PG]
    suite,name,c,r,h,_=SPECS[job[0]]
    if (tuple(a[k] for k in SHARED[:7])!=(suite,job[0],name,c,1.,r,h)
            or digest(initial_pose(job))!=a["pose_hash"]):
        raise ValueError("input or pose")
    v=Vision(Fixture(name,None,c),1.,tuple(a["camera_"+k] for k in ("x","y","yaw")),r,h)
    for m,internal in zip(NAMES,METHODS):
        row=cell[m]
        tier=row["tier"]
        if (tier not in (1,2,3) or (m in BASES and tier!=BASES.index(m)+1)
                or (m==SIMPLE and tier!=scalar(c,1.,r))):
            raise ValueError("incorrect fixed rule")
        src=row["source"]
        if src!=BASES[int(tier)-1] and not (tier==1 and m in (RIGID,PG) and src==m):
            raise ValueError("incorrect branch")
        if any(cell[src][k]!=row[k] for k in PATH):
            raise ValueError("trajectory substitution")
        if (row["c_in_mm"] is not None or row["tol_out_mm"]!=tolerance(c)
                or any(row[k]!=v0 for k,v0 in endpoints(row).items())
                or row["load"]!=(row["stop"]=="load")
                or row["load"]!=(row["peak_force_N"]>12 or row["peak_moment_Nm"]>.5)
                or row["steps"]*.5!=row["time_ms"]):
            raise ValueError("endpoint")
        obs,action=json.loads(row["probes"]),json.loads(row["action"])
        if len(obs)!=row["probe_count"] or len(obs) not in {1:[0],2:[1],3:range(1,5)}[tier]:
            raise ValueError("probe budget")
        if m in (PG,RIGID):
            if tier!= (1 if row["margin"]>=-TINY else 2 if a["phi_funnel"]>=.5 else 3):
                raise ValueError("gate")
        if full and m!=SIMPLE:
            route,_=replay(v,internal,obs,action,row["decision"])
            if route and (route["tier"]!=tier or route["p_hit"]!=a["phi_funnel"]
                          or route["margin"]!=row["margin"]):
                raise ValueError("decision replay")
    if cell[SIMPLE]["decision"]!=cell[cell[SIMPLE]["source"]]["decision"]:
        raise ValueError("scalar replay")


def publish(wait=False):
    rows=[]
    for i,j in enumerate(jobs(),1):
        path=LOCAL/(key(j)+".json")
        while wait and not path.exists():
            time.sleep(2.)
        block=list(pack(j,read(path)))
        check_case(j,{r["method"]:r for r in block},True)
        rows.extend(block)
        if i%16==0:
            print("replayed",i,flush=True)
    write_csv(OUT/"summary.csv",rows)


def audit(rows,full=False):
    cases=group(rows,"case")
    if len(rows)!=len(jobs())*len(NAMES) or set(cases)!={(key(j),) for j in jobs()}:
        raise ValueError("cohort")
    old=load(FINAL_OUT/"routing_audit.csv")
    for field in ("noise_hash","pose_hash"):
        fresh={rows0[0][field] for rows0 in cases.values()}
        if len(fresh)!=len(cases) or fresh.intersection(a[field] for a in old):
            raise ValueError("non-independent holdout")
    for j in jobs():
        check_case(j,{r["method"]:r for r in cases[key(j),]},full)


def strata(rows):
    result=defaultdict(lambda:defaultdict(list))
    for row in sorted(rows,key=lambda r:r["case"]):
        for scope in ("ALL",row["suite"],row["subgroup"]):
            result[scope][row["method"]].append(row)
    return result


def stats(block):
    t=np.array([r["time_ms"] for r in block])*.001
    counts=[sum(int(r[k]) for r in block) for k in OUTCOMES]
    return dict(n=len(block),**dict(zip(("P","N","S","overload"),counts)),
                mean_probes=np.mean([r["probe_count"] for r in block]),
                mean_s=t.mean(),median_s=float(np.median(t)),p95_s=np.percentile(t,95),
                **{"T"+str(i):sum(r["tier"]==i for r in block) for i in (1,2,3)})


def pairs(groups):
    for scope,methods in groups.items():
        left=methods[PG]
        for m in (SIMPLE,RIGID,*BASES):
            right=methods[m]
            if [r["case"] for r in left]!=[r["case"] for r in right]:
                raise ValueError("pair id")
            both=list(zip(left,right))
            for k in OUTCOMES:
                x=sum(a[k] and not b[k] for a,b in both)
                y=sum(b[k] and not a[k] for a,b in both)
                p=binomtest(x,x+y,.5,alternative="two-sided").pvalue if x+y else 1.
                yield dict(scope=scope,left=PG,right=m,metric=k,n=len(left),
                           both=sum(a[k] and b[k] for a,b in both),pg_only=x,other_only=y,
                           neither=sum(not a[k] and not b[k] for a,b in both),
                           delta_pp=100*(x-y)/len(left),mcnemar_exact_p=p,
                           tier_diff=sum(a["tier"]!=b["tier"] for a,b in both),
                           path_diff=sum(a["trajectory"]!=b["trajectory"] for a,b in both),
                           probes_saved=np.mean([b["probe_count"]-a["probe_count"] for a,b in both]),
                           seconds_saved=np.mean([b["time_ms"]-a["time_ms"] for a,b in both])*.001)


def thresholds(groups):
    """Read only M4 and B paths of the same trial. No simulation or outcome-driven choice."""
    for scope in ("B-Band","B-Shape"):
        cell=groups[scope]
        for tau in TAUS:
            chosen=[]
            for a,b in zip(cell["M4"],cell[BLIND],strict=True):
                if a["case"]!=b["case"] or a["phi_funnel"]!=b["phi_funnel"]:
                    raise ValueError("threshold pairing")
                chosen.append(a if a["phi_funnel"]>=tau else b)
            yield dict(scope=scope,tau=tau,**stats(chosen),
                       trajectory_digest=sha256("".join(a["trajectory"] for a in chosen).encode()).hexdigest())


def yaw_counterfactual(rows):
    """Keep the same camera, stroke and translation prior. Remove only yaw clipping."""
    table = []
    for row in rows:
        x, y, yaw = (row["camera_"+a] for a in ("x","y","yaw"))
        h = row["angle"]
        v = Vision(Fixture(row["shape"],None,row["c_out_mm"]),row["bevel"],
                   (x,y,yaw),row["radius"],h)
        parts = initial(v)
        lo, hi = parts[0].lo, parts[-1].hi
        complete = [Piece("rim",yaw-h,yaw+h,parts[0].polygon)]
        _, margin, ok = solve(v,complete,min(.5,.5*v.bevel))
        table.append(dict(case=row["case"],yaw=yaw,effective_span=hi-lo,
                          clipped=bool(hi-lo<2*h-1e-9),tier=int(row["tier"]),
                          full_span_tier=gate(ok,row["phi_funnel"]),
                          actual_margin_mm=row["margin"],full_span_margin_mm=margin))
    return table


def analyze():
    rows=load(OUT/"summary.csv")
    audit(rows)
    groups=strata(rows)
    write_csv(OUT/"pairs.csv",list(pairs(groups)))
    write_csv(OUT/"threshold_sensitivity.csv",list(thresholds(groups)))
    data=dict(seed=SEED,n=len(jobs()),rows=len(rows),
              integrated=sum(r["source"]==r["method"] for r in rows),
              yaw_audit=yaw_counterfactual(groups["BY2_G2_large_yaw"][PG]),
              geometry=geometry(),BB2_G4_geometry_only=probability(Fixture(G4,None,.8),1.,2.6,.5),
              cells={s:{m:stats(b) for m,b in cell.items()} for s,cell in groups.items()},
              overload_cases={m:[r["case"] for r in b if r["load"]] for m,b in groups["ALL"].items()},
              sha256={p.name:sha256(p.read_bytes()).hexdigest() for p in sorted(OUT.glob("*.csv"))})
    (OUT/"metrics.json").write_text(json.dumps(data,indent=2,allow_nan=False)+"\n")
    print("Audited",data["rows"],"paired method outcomes",data["integrated"],"integrations")


if __name__=="__main__":
    ap=argparse.ArgumentParser()
    ap.add_argument("--publish",action="store_true")
    ap.add_argument("--wait",action="store_true")
    args=ap.parse_args()
    if args.publish:
        publish(args.wait)
    analyze()
