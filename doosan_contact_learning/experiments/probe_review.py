"""Paired replay with sensing and final correction chosen from arrived data."""
import argparse
import json
import numpy as np
from pathlib import Path
from .active_probe import CFG, ROOT, PROTOCOL, PATHS, FORK, DECIDE, MENU, design, metrics, save
from .records import record_run, _sha256
from .wrist_review import select, visible
from .check_v53 import verify, read

SOURCE = ROOT/"outputs/active_probe/20261223T070850_252366Z_b5566fff7034"


def policies(first,wait,probe):
    early = first["shifted"]
    uncertain = early==0
    def fallback(a):
        return np.where(a==0,1,a)
    fixed = fallback(early)
    late = fallback(probe["shifted"])
    # action codes 0..2 on passive path, 3..5 on active path
    return dict(direct=early,fixed=fixed,reverse=np.where(uncertain,2,early),
                active=np.where(uncertain,3+late,early),
                delayed=np.where(uncertain,fallback(wait["shifted"]),early),
                blind=fixed+3*uncertain,always_probe=3+late,
                always_wait=fallback(wait["shifted"]),
                tool_error=first["tool_error"],fy=first["fy"],
                plus=first["plus"],minus=first["minus"])


def replay(traces,case,cfg,j,profile,table):
    n = cfg["sensor_repeats"]
    seed = cfg["seed"]
    def observe(t,at):
        return select(*visible(t,cfg["profiles"][profile],n,[seed,j,at],[seed,j//2,900],fork=at))
    wait,probe = traces
    choices = policies(observe(wait,FORK),observe(wait,DECIDE),observe(probe,DECIDE))
    angle = wait[FORK-16,3]+np.random.default_rng([seed,j,201]).normal(0,.0005,n)
    choices["vision"] = np.where(abs(angle)<=.015,0,np.where(angle>0,2,1))
    labels = np.array([r["completed"] for r in table])
    baseline = labels[choices["fixed"]]
    rows = []
    for name,act in choices.items():
        outcome = labels[act]
        row = dict(parent=case["parent"],family=case["family"],block=case["block"],sign=case["sign"],
                   profile=profile,method=name,rate=outcome.mean(),probe=(act>=3).mean(),
                   gain=(outcome&~baseline).mean(),loss=(~outcome&baseline).mean(),
                   changed=(act%3!=choices["fixed"]).mean())
        for key in ("overload","violation","sense_bad","contact","peak_n","peak_nm","impulse_ns","sense_ns"):
            row[key] = np.array([r[key] for r in table])[act].mean()
        for i,r in enumerate(table):
            row[r["path"]+"_"+r["action"]] = int((act==i).sum())
        rows.append(row)
    return rows


def summarize(rows,cfg):
    stats,paired = [],[]
    rng = np.random.default_rng(cfg["seed"]+1)
    families = cfg["families"]
    n = cfg["blocks"]
    draws = rng.integers(n,size=(4000,len(families),n))
    fields = ("rate","probe","gain","loss","changed","overload","violation","sense_bad",
              "contact","peak_n","peak_nm","impulse_ns","sense_ns")
    for profile in cfg["profiles"]:
        scores = {}
        for method in dict.fromkeys(r["method"] for r in rows):
            group = [r for r in rows if r["profile"]==profile and r["method"]==method]
            lookup = {(r["family"],r["block"],r["sign"]):r["rate"] for r in group}
            scores[method] = np.array([[np.mean([lookup[f,i,s] for s in (-1,1)])
                                       for i in range(n)] for f in families])
            for f in [*families,"all"]:
                subset = [r for r in group if f=="all" or r["family"]==f]
                stats.append(dict(profile=profile,method=method,family=f,
                                  **{k:np.mean([r[k] for r in subset]) for k in fields}))
        for method in scores:
            diff = scores["active"]-scores[method]
            sample = diff[np.arange(len(families))[None,:,None],draws].mean(axis=(1,2))
            lo,hi = np.quantile(sample,[.025,.975])
            paired.append(dict(profile=profile,baseline=method,delta=diff.mean(),lo=lo,hi=hi))
    return stats,paired


def audit(src,case,entries,cfg,ep):
    traces,table = [],[]
    for path in PATHS:
        for action in MENU:
            row = entries[case["parent"],path,action]
            with np.load(src/case["parent"]/f"{path}_{action}.npz") as data:
                t = data["trace"]
            result = metrics(t,cfg,ep)
            if any(str(v)!=row[k] for k,v in {**case,**result}.items()):
                raise ValueError("branch drift")
            if action==MENU[0]:
                traces.append(t[:DECIDE].copy())
            np.testing.assert_array_equal(t[:FORK],traces[0][:FORK])
            np.testing.assert_array_equal(t[:DECIDE],traces[-1])
            table.append(dict(path=path,action=action,**result))
    return traces,table


def run(src):
    verify(src,"active_probe")
    with record_run("probe_review",CFG) as rec:
        cfg = rec.parameters
        cases = list(design(cfg))
        if (cfg!=json.loads((src/"config.json").read_bytes())
                or cases!=json.loads((src/"design.json").read_bytes())
                or (src/"protocol.md").read_bytes()!=PROTOCOL.read_bytes()):
            raise ValueError("protocol drift")
        branches = read(src/"branches.csv")
        entries = {(r["parent"],r["path"],r["action"]):r for r in branches}
        if len(entries)!=len(branches) or len(entries)!=6*len(cases):
            raise ValueError("incomplete menu")
        model = json.loads((src/"placement.json").read_bytes())
        ep = json.loads((src/"endpoints.json").read_bytes())["placement"]
        rows = []
        for j,case in enumerate(cases):
            traces,table = audit(src,case,entries,model,ep)
            for profile in cfg["profiles"]:
                rows.extend(replay(traces,case,cfg,j,profile,table))
        stats,paired = summarize(rows,cfg)
        for name,items in (("decisions",rows),("rates",stats),("contrasts",paired)):
            save(rec.path/(name+".csv"),items)
        rec.summary.update(source=src.name,digest=_sha256(src/"manifest.json"),rows=len(rows))
    print(rec.path)


if __name__=="__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--source",type=Path,default=SOURCE)
    run(parser.parse_args().source.resolve())
