"""Causal counterfactual scoring. Hidden slot errors are used for simulation and audit only."""
import argparse
from collections import defaultdict
import json
from pathlib import Path
import numpy as np
from .probe_choice import CFG, PROTOCOL, ROOT, PATHS, design, peg_cases, save, record_run
from .active_probe import metrics, FORK, DECIDE, MENU
from .wrist_review import visible, ARM
from .check_v53 import read, verify
from .records import _sha256

SOURCE = ROOT/"outputs/probe_choice/20261223T073526_128566Z_64d8161e90a9"
KEYS = [p+"_"+a for p in PATHS for a in MENU]
LEVELS = {"clear":.0005,"blur":.030,"hidden":None}


def policies(x,angle,level,zero,early,wait,late,normal):
    # Codes 0..2 early, 3..5 wait, 6..8 probe. Positive fallback in the dead zone.
    def pick(signal):
        return np.where(signal < -10,2,1)
    def gate(signal):
        return abs(signal)<=10
    def choose(mask,now,later):
        return np.where(mask,6+pick(later),pick(now))
    pre,post = early-zero,late-zero
    corrected = choose(gate(pre),pre,post)
    raw = choose(gate(early),early,late)
    vision = np.where(angle>0,2,1)
    trust = abs(angle)>=(.015 if level=="clear" else .060)
    if level=="hidden":
        vision = np.ones_like(raw)
        trust = np.zeros_like(raw,dtype=bool)
    return dict(early=pick(early),wait=3+pick(wait),always=6+pick(late),
                position=choose(x<22e-6,early,late),active=raw,
                post_only=choose(gate(early),early,late-early),
                calibrated=corrected,always_cal=6+pick(post),
                position_cal=choose(x<22e-6,pre,post),
                force_cal=choose(abs(normal)<.003,pre,post),
                early_cal=pick(pre),vision=vision,
                fusion=np.where(trust,vision,corrected),
                fusion_always=np.where(trust,vision,6+pick(post)))


def signals(traces,j,cfg,profile):
    seed,n = cfg["seed"],cfg["sensor_repeats"]
    drift = np.random.default_rng([seed,j//4,200]).choice([-1,1],n)*20
    def sample(t,at):
        w,_,_ = visible(t,cfg["profiles"][profile],n,[seed,j,at],[seed,j//4,900],fork=at)
        signal = (w[:,-4:,3]+ARM*w[:,-4:,1]).mean(axis=1)*1e6
        if profile=="drift":
            signal += drift*(at-360)/(DECIDE-360)
        return signal,w[:,-4:,2].mean(axis=1)
    early,wait,probe = traces
    baseline,_ = sample(early,360)
    first,force = sample(early,FORK)
    return baseline,first,sample(wait,DECIDE)[0],sample(probe,DECIDE)[0],force


def audit(src,c,entries,model,ep):
    traces,table = [],[]
    for path in PATHS:
        k = FORK if path=="early" else DECIDE
        for action in MENU:
            with np.load(src/c["parent"]/f"{path}_{action}.npz") as f:
                t = f["trace"]
            row = entries[c["parent"],path,action]
            values = metrics(t,model,ep,decision=k,clearance_m=c["clearance_m"],extra=True)
            if any(str(v)!=row[key] for key,v in {**c,**values}.items()):
                raise ValueError("physical result changed")
            if action=="maintain":
                traces.append(t[:k].copy())
            np.testing.assert_array_equal(t[:FORK],traces[0][:FORK])
            np.testing.assert_array_equal(t[:k],traces[-1])
            table.append(values)
    if traces[0][:360,12:18].any():
        raise ValueError("loaded baseline")
    return traces,table


def score(c,j,cfg,traces,table):
    n = cfg["sensor_repeats"]
    epsilon = np.random.default_rng([cfg["seed"],j,45]).normal(size=n)
    labels = np.array([r["completed"] for r in table])
    for profile in cfg["profiles"]:
        obs = signals(traces,j,cfg,profile)
        for level,sd in LEVELS.items():
            angle = np.zeros(n) if sd is None else traces[0][FORK-16,3]+epsilon*sd
            options = policies(c["x"],angle,level,*obs)
            base = labels[options["active"]]
            for name,act in options.items():
                ok = labels[act]
                probe = act>=6
                row = dict(parent=c["parent"],block=c["block"],profile=profile,level=level,method=name,
                    rate=ok.mean(),probe=probe.mean(),skip_fail=(~ok&~probe).mean(),
                    probe_fail=(~ok&probe).mean(),gain=(ok&~base).mean(),loss=(~ok&base).mean())
                for key in ("overload","violation","time_ms","impulse_ns","until_ns"):
                    row[key] = np.array([r[key] for r in table])[act].mean()
                row.update(zip(KEYS,np.bincount(act,minlength=9).tolist()))
                yield row


def aggregate(rows,cfg):
    groups = defaultdict(list)
    for r in rows:
        groups[r["profile"],r["level"],r["method"]].append(r)
    n = cfg["blocks"]
    draws = np.random.default_rng(cfg["seed"]+5).integers(n,size=(4000,n))
    rates,contrasts = [],[]
    for (p,l,m),items in groups.items():
        fields = ("rate","probe","skip_fail","probe_fail","gain","loss","overload","violation",
                  "time_ms","impulse_ns","until_ns")
        rates.append(dict(profile=p,level=l,method=m,**{k:np.mean([r[k] for r in items]) for k in fields}))
        if m not in ("calibrated","fusion","fusion_always"):
            continue
        for base in ("active","always","always_cal","position_cal","force_cal","early_cal","vision","calibrated"):
            other = {r["parent"]:r["rate"] for r in groups[p,l,base]}
            diff = np.array([np.mean([r["rate"]-other[r["parent"]] for r in items if r["block"]==b])
                             for b in range(n)])
            lo,hi = np.quantile(diff[draws].mean(axis=1),[.025,.975])
            contrasts.append(dict(profile=p,level=l,method=m,baseline=base,delta=diff.mean(),lo=lo,hi=hi))
    return rates,contrasts


def run(src):
    verify(src,"probe_choice")
    with record_run("choice_review",CFG) as rec:
        cfg = rec.parameters
        if cfg!=json.loads((src/"config.json").read_bytes()) or PROTOCOL.read_bytes()!=(src/"protocol.md").read_bytes():
            raise ValueError("config drift")
        model = json.loads((src/"placement.json").read_bytes())
        ep = json.loads((src/"endpoints.json").read_bytes())["placement"]
        branches = read(src/"branches.csv")
        entries = {(r["parent"],r["path"],r["action"]):r for r in branches}
        if len(entries)!=len(branches) or len(entries)!=36*cfg["blocks"]:
            raise ValueError("menu drift")
        rows,parents = [],[]
        for j,c in enumerate(design(cfg)):
            ts,table = audit(src,c,entries,model,ep)
            force = np.linalg.norm(ts[0][:,12:15],axis=1).max()
            parents.append(dict(**c,contact=force>.003,peak_n=force,
                success="|".join(k for k,r in zip(KEYS,table) if r["completed"])))
            rows.extend(score(c,j,cfg,ts,table))
        rates,contrasts = aggregate(rows,cfg)
        for name,values in (("parents",parents),("decisions",rows),("rates",rates),("contrasts",contrasts)):
            save(rec.path/(name+".csv"),values)
        rec.summary.update(source=src.name,digest=_sha256(src/"manifest.json"),rows=len(rows))
    print(rec.path)


if __name__=="__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--source",type=Path,default=SOURCE)
    run(parser.parse_args().source.resolve())
