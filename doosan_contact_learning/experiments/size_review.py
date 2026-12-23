"""Counterfactual scoring of causal probe choices on held-together physical branches."""
import argparse
from collections import defaultdict
import json
from pathlib import Path
import numpy as np
from contact_sim.placement import outline,walls
from .probe_size import CFG,PROTOCOL,ROOT,design,save,record_run
from .active_probe import FORK,DECIDE,MENU,metrics
from .choice_review import signals
from .check_v53 import read,verify
from .records import _sha256

SOURCE = ROOT/"outputs/probe_size/20261223T074332_356345Z_0065e98551c9"
LEVELS = {"fine":4,"coarse":12,"hidden":None}


def geometry(model,targets,yaw,estimate,width):
    """Return fractions of 90 design points per estimate and target. Lengths in microns."""
    poly = outline(model)*1e6
    normal,_,limits = walls(poly)
    angles = yaw+np.array([-.039,-.0365,-.034,.034,.0365,.039])
    c,s = np.cos(angles),np.sin(angles)
    rotation = np.stack([c,s,-s,c],axis=1).reshape(-1,2,2)
    excess = (poly@rotation@normal.T).max(axis=1)-limits
    low = np.maximum(-19,estimate-width)
    high = np.minimum(19,estimate+width)
    if (low>high).any():
        raise ValueError("empty slot interval")
    dx = np.linspace(low,high,5,axis=-1)[:,None,:]+np.asarray(targets)[None,:,None]
    over = (excess+dx[...,None,None]*normal[:,0]).max(axis=-1)
    over = over[...,None]-np.array([146.,150.,154.])
    threshold = model["penetration_m"]*1e6
    return [flag.mean(axis=(-1,-2,-3)) for flag in ((over>0)&(over<=threshold),over>threshold)]


def choose(contact,risk,limit):
    score = np.where(risk<=limit,contact,0.)
    return np.where(score.max(axis=1)>0,1+score.argmax(axis=1),0)


def routes(first,force,pred,unfiltered,position,targets):
    gate = abs(force)<.003
    paths = dict(direct=np.zeros_like(pred),predicted=np.where(gate,pred,0),
                 position=np.where(gate,position,0),unfiltered=np.where(gate,unfiltered,0),
                 wrist=np.where(abs(first)<=10,pred,0),geometry=pred)
    # Post hoc matched controls for the geometry-only path (no force trigger).
    paths.update(position_only=position,unfiltered_only=unfiltered)
    for i,target in enumerate(targets,1):
        paths["always_"+str(target)] = np.full_like(pred,i)
        paths["force_"+str(target)] = np.where(gate,i,0)
    return paths


def audit(src,c,entries,model,ep,paths):
    traces,table = [],[]
    for path in paths:
        k = FORK if path=="early" else DECIDE
        for action in MENU:
            with np.load(src/c["parent"]/f"{path}_{action}.npz") as data:
                t = data["trace"]
            row = entries[c["parent"],path,action]
            result = metrics(t,model,ep,decision=k,clearance_m=c["clearance_m"],extra=True)
            if any(str(v)!=row[key] for key,v in {**c,**result}.items()):
                raise ValueError("branch mismatch")
            if action=="maintain":
                traces.append(t[:k].copy())
            np.testing.assert_array_equal(t[:FORK],traces[0][:FORK])
            np.testing.assert_array_equal(t[:k],traces[-1])
            if k==DECIDE:
                np.testing.assert_allclose(t[k-1,28],float(path)*1e-6+c["slot_error"],atol=1e-12,rtol=0)
            table.append(result)
    if traces[0][:360,12:18].any():
        raise ValueError("baseline contact")
    return traces,table


def replay(c,j,cfg,model,traces,table,paths,checks):
    targets = cfg["targets_um"]
    n = cfg["sensor_repeats"]
    errors = np.random.default_rng([cfg["seed"],j//2,887]).uniform(-1,1,n)
    lookups = {}
    for level,width in LEVELS.items():
        estimate = np.zeros(n) if width is None else c["slot_error"]*1e6+errors*width
        contact,risk = geometry(model,targets,c["tool_yaw"],estimate,width or 19)
        pred = choose(contact,risk,cfg["risk_limit"])
        for i,target in enumerate(targets,1):
            result = table[3*i]
            accepted = (risk[:,i-1]<=cfg["risk_limit"])&(contact[:,i-1]>0)
            checks.append(dict(parent=c["parent"],level=level,target=target,
                accepted=int(accepted.sum()),selected=int((pred==i).sum()),
                contact_score=contact[:,i-1].mean(),risk_score=risk[:,i-1].mean(),
                actual_contact=result["contact"],sense_bad=result["sense_bad"],
                possible=any(r["completed"] for r in table[3*i:3*i+3])))
        pos = 1+abs(np.array(targets)+estimate[:,None]-40).argmin(axis=1)
        lookups[level] = pred,choose(contact,risk,1.),pos
    labels = np.array([r["completed"] for r in table])
    possible = labels.reshape(len(paths),3).any(axis=1)
    keys = [p+"_"+a for p in paths for a in MENU]
    for profile in cfg["profiles"]:
        # Same noise at both potential late windows, across all three alternative targets.
        zero,first,a,b,force = signals(traces[:3],j,cfg,profile)
        last = signals((traces[0],traces[1],traces[3]),j,cfg,profile)[3]
        values = np.stack([first,a,b,last],axis=1)-zero[:,None]
        for level,lookup in lookups.items():
            options = routes(values[:,0],force,*lookup,targets)
            for method,path in options.items():
                signal = values[np.arange(n),path]
                act = path*3+np.where(signal < -10,2,1)
                ok = labels[act]
                r = dict(parent=c["parent"],block=c["block"],profile=profile,level=level,
                         method=method,rate=ok.mean(),probe=(path>0).mean(),
                         empty=(~possible[path]).mean(),wrong=(~ok&possible[path]).mean())
                for key in FIELDS[4:]:
                    r[key] = np.array([x[key] for x in table])[act].mean()
                r.update(zip(keys,np.bincount(act,minlength=len(keys)).tolist()))
                yield r


FIELDS = ("rate","probe","empty","wrong","sense_bad","contact","overload","violation",
          "time_ms","impulse_ns","until_ns")


def aggregate(rows,cfg):
    groups = defaultdict(list)
    for r in rows:
        groups[r["profile"],r["level"],r["method"]].append(r)
    n = cfg["blocks"]
    draws = np.random.default_rng(cfg["seed"]+5).integers(n,size=(4000,n))
    rates,paired = [],[]
    for (p,l,m),items in groups.items():
        rates.append(dict(profile=p,level=l,method=m,**{k:np.mean([r[k] for r in items]) for k in FIELDS}))
        if m not in ("predicted","geometry"):
            continue
        bases = ("direct","force_28","force_40","force_52","position","unfiltered","wrist","geometry")
        for base in bases if m=="predicted" else ("position_only","unfiltered_only"):
            for key in ("rate","sense_bad","overload","time_ms"):
                other = {r["parent"]:r[key] for r in groups[p,l,base]}
                diff = np.array([np.mean([r[key]-other[r["parent"]] for r in items if r["block"]==b])
                                 for b in range(n)])
                lo,hi = np.quantile(diff[draws].mean(axis=1),[.025,.975])
                paired.append(dict(profile=p,level=l,method=m,baseline=base,metric=key,delta=diff.mean(),lo=lo,hi=hi))
    return rates,paired


def run(src):
    verify(src,"probe_size")
    with record_run("size_review",CFG) as rec:
        cfg = rec.parameters
        if cfg!=json.loads((src/"config.json").read_bytes()) or PROTOCOL.read_bytes()!=(src/"protocol.md").read_bytes():
            raise ValueError("protocol drift")
        model = json.loads((src/"placement.json").read_bytes())
        ep = json.loads((src/"endpoints.json").read_bytes())["placement"]
        paths = ["early",*map(str,cfg["targets_um"])]
        branches = read(src/"branches.csv")
        entries = {(r["parent"],r["path"],r["action"]):r for r in branches}
        if len(entries)!=len(branches) or len(entries)!=48*cfg["blocks"]:
            raise ValueError("menu drift")
        rows,checks = [],[]
        for j,c in enumerate(design(cfg)):
            ts,table = audit(src,c,entries,model,ep,paths)
            rows.extend(replay(c,j,cfg,model,ts,table,paths,checks))
        rates,paired = aggregate(rows,cfg)
        for name,values in (("geometry",checks),("decisions",rows),("rates",rates),("contrasts",paired)):
            save(rec.path/(name+".csv"),values)
        rec.summary.update(source=src.name,digest=_sha256(src/"manifest.json"),rows=len(rows))
    print(rec.path)


if __name__=="__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--source",type=Path,default=SOURCE)
    run(parser.parse_args().source.resolve())
