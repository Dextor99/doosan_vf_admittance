"""Frozen causal policies and paired noise replay from new guided assembly forks."""
import argparse
from collections import defaultdict
from hashlib import sha256
import json
from pathlib import Path
import numpy as np
from contact_sim.wrist_pair import ARM
from .wrist_replication import CFG,FORK,MENU,yr,ROOT,design
from .records import record_run
from .check_v53 import verify,read
from .identify import checked
from .peg_dual import save

SOURCE = ROOT/"outputs/wrist_replication/20261223T070143_055893Z_ec41878b733a"
DIGEST = "7e4dbeade8f5d5153efd04da36f5d9cffb2394e259d8a83aed759df4fd87af83"


def visible(tr,profile,n,seed,block_seed,*,fork=FORK):
    delay,tau,sd_f,sd_m,bias,quant = profile
    last = fork-4*delay
    idx = last-np.arange(7,-1,-1)*8
    if idx[0]<0 or last>=fork or len(tr)<fork:
        raise ValueError("invalid causal window")
    clean = tr[:last+1,32:38].copy()
    if tau:
        decay = np.exp(-.25/tau)
        for i in range(1,len(clean)):
            clean[i] += decay*(clean[i-1]-clean[i])
    rng = np.random.default_rng(seed)
    w = clean[idx]+rng.normal(size=(n,8,6))*np.array([sd_f*.001]*3+[sd_m*1e-6]*3)
    w[:,:,3] += np.random.default_rng(block_seed).choice([-1,1],size=(n,1))*bias*1e-6
    if quant:
        w[:,:,3:] = np.rint(w[:,:,3:]/(quant*1e-6))*quant*1e-6
    pose_idx = fork-4-np.arange(7,-1,-1)*4
    hand = tr[pose_idx,20:24]+rng.normal(size=(n,8,4))*np.array([2e-6]*3+[.0005])
    err = hand-tr[pose_idx,28:32]
    return w,hand[:,-1,3],err


def select(w,yaw,err):
    """Indices 0,1,2 denote maintain, plus, minus. No true state or label input."""
    if w.ndim!=3 or w.shape[1:]!=(8,6) or not np.isfinite(w).all():
        raise ValueError("invalid history")
    def sign(s,dead=0.):
        return np.where(s>dead,1,np.where(s< -dead,2,0))
    fy = w[:,:,1].mean(axis=1)
    mx = w[:,-4:,3].mean(axis=1)
    avg = sign(fy,.003)
    residual = err[:,:,3].mean(axis=1)
    return dict(maintain=np.zeros(len(yaw),int),plus=np.ones(len(yaw),int),minus=np.full(len(yaw),2),
        tool=sign(-yaw,.015),tool_error=sign(residual),tool_opposite=sign(-residual),
        current=sign(w[:,-1,1],.003),history=avg,fy=sign(fy),fy_opposite=sign(-fy),
        mx=sign(mx,1e-5),moment=np.where(avg==0,sign(mx,1e-5),avg),
        last=np.where(avg==0,sign(w[:,-1,3],1e-5),avg),
        shifted=sign(mx+ARM*w[:,-4:,1].mean(axis=1),1e-5))


def check(src,c,entries,model,ep):
    folder = src/c["parent"]
    prefix = None
    labels = []
    residual = 0
    for action in MENU:
        row = entries[action]
        with np.load(folder/(action+".npz")) as data:
            tr = data["trace"]
        if tr.shape!=(3461,38) or not np.isfinite(tr).all():
            raise ValueError("incomplete trace")
        if prefix is None:
            prefix = tr[:FORK]
        np.testing.assert_array_equal(prefix,tr[:FORK])
        if sha256(prefix.tobytes()).hexdigest()!=row["prefix"]:
            raise ValueError("prefix hash")
        held,end,bad = yr.evaluate(tr,model,ep)
        if ((row["completed"]=="True")!=end["completed"] or (row["held"]=="True")!=held["constrained"]
                or (row["prefix_ok"]=="True")==bad[:FORK].any() or row["reason"]!=end["failure"]):
            raise ValueError("endpoint mismatch")
        np.testing.assert_array_equal(tr[:,19],np.arange(len(tr))>=2980)
        if tr[2980:,8:12].any():
            raise ValueError("drive after release")
        # Force balance in the compensated hand frame, including solver residual.
        delta = tr[:2980,32:35]+(tr[:2980,8:11]-[0,0,.1962])*[1,-1,-1]
        residual = max(residual,abs(delta).max())
        labels.append(end["completed"])
    return prefix,np.array(labels),residual


def intervals(rows,cfg):
    groups = defaultdict(list)
    for r in rows:
        groups[r["profile"],r["method"]].append(r)
    rng = np.random.default_rng(cfg["seed"]+2026)
    n = cfg["blocks"]
    draws = rng.integers(n,size=(4000,len(cfg["families"]),n))
    def matrix(key,field):
        items = {(r["family"],r["block"],r["sign"]):r[field] for r in groups[key]}
        return np.array([[np.mean([items[f,i,s] for s in (-1,1)]) for i in range(n)] for f in cfg["families"]])
    stats = []
    for key in groups:
        profile,method = key
        score = matrix(key,"rate")
        for family,values in zip([*cfg["families"],"all"],[*score,score]):
            stats.append(dict(profile=profile,method=method,family=family,rate=values.mean()))
    paired = []
    for profile in cfg["profiles"]:
        score = matrix((profile,"moment"),"rate")
        for method in ("plus","minus","history","last","shifted","vision","fy","fy_opposite"):
            diff = score-matrix((profile,method),"rate")
            values = diff[np.arange(len(diff))[None,:,None],draws].mean(axis=(1,2))
            lo,hi = np.quantile(values,[.025,.975])
            paired.append(dict(profile=profile,baseline=method,delta=diff.mean(),lo=lo,hi=hi))
    return stats,paired


def run(src):
    if src==SOURCE:
        checked(src/"manifest.json",DIGEST)
    verify(src,"wrist_replication")
    with record_run("wrist_review",CFG) as rec:
        cfg = rec.parameters
        if json.loads((src/"config.json").read_bytes())!=cfg:
            raise ValueError("design drift")
        cases = list(design(cfg))
        if cases!=json.loads((src/"design.json").read_bytes()):
            raise ValueError("paired inputs changed")
        entries = defaultdict(dict)
        for row in read(src/"branches.csv"):
            group = entries[row["parent"]]
            if row["action"] in group:
                raise ValueError("duplicate branch")
            group[row["action"]] = row
        if set(entries)!={c["parent"] for c in cases} or any(set(d)!=set(MENU) for d in entries.values()):
            raise ValueError("menu changed")
        model = json.loads((src/"placement.json").read_bytes())
        ep = json.loads((src/"endpoints.json").read_bytes())["placement"]
        parents,rows = [],[]
        n = cfg["sensor_repeats"]
        for j,c in enumerate(cases):
            name = c["parent"]
            t,labels,residual = check(src,c,entries[name],model,ep)
            row = entries[name]["maintain"]
            parents.append(dict(**c,successful="|".join(np.array(MENU)[labels]),prefix_ok=row["prefix_ok"],
                contact_step=row["contact_step"],residual_n=residual,
                last_mx_uNm=t[572,35]*1e6,mean_mx_uNm=t[548:573:8,35].mean()*1e6,
                mean_fy_mN=t[516:573:8,33].mean()*1e3,tool_error_mrad=(t[576,23]-t[576,31])*1000))
            for profile,params in cfg["profiles"].items():
                w,yaw,err = visible(t,params,n,[cfg["seed"],j,100],[cfg["seed"],j//2,900])
                decisions = select(w,yaw,err)
                angle = t[FORK-16,3]+np.random.default_rng([cfg["seed"],j,201]).normal(0,.0005,n)
                decisions["vision"] = np.where(abs(angle)<=.015,0,np.where(angle>0,2,1))
                truth = t[548:573:8,15].mean()
                decisions["contact_proxy"] = np.full(n,0 if abs(truth)<=1e-5 else (1 if truth>0 else 2))
                base = decisions["history"]
                for method,act in decisions.items():
                    outcome = labels[act]
                    rows.append(dict(parent=name,family=c["family"],block=c["block"],sign=c["sign"],
                        profile=profile,method=method,rate=outcome.mean(),changed=(act!=base).mean(),
                        gain=(outcome&~labels[base]).mean(),loss=(~outcome&labels[base]).mean(),
                        **{a:int((act==i).sum()) for i,a in enumerate(MENU)}))
        stats,paired = intervals(rows,cfg)
        for filename,table in (("parents",parents),("decisions",rows),("rates",stats),("contrasts",paired)):
            save(rec.path/(filename+".csv"),table)
        rec.summary.update(source=src.name,parents=len(parents),repeats=n,max_balance_n=max(p["residual_n"] for p in parents))
    print(rec.path)


if __name__=="__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--source",type=Path,default=SOURCE)
    run(parser.parse_args().source.resolve())
