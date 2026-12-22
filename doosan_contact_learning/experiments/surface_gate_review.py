"""Read-only R4 surface diagnostics, without drawing additional trajectories."""
from collections import Counter
from itertools import combinations
from statistics import fmean, stdev
import json

import numpy as np

from .gate import select
from .gate_review import confusion, interval
from .peg_dual import save
from .recheck import archive, rows
from .records import ROOT, _sha256, record_run
from .surface_gate import MENU, METHODS, design, forces, inputs, peaks

CONFIG = ROOT/"configs"/"surface_gate_review.json"


def actions(state):
    return list(filter(None, state["allowed"].split("|")))


def index(states, records, phase, trials):
    expected = {(s["episode_id"], a, t) for s in states for a in actions(s) for t in trials}
    result = {}
    for r in records:
        key = r["episode_id"], r["first"], int(r["trial"])
        if r["phase"] != phase or key not in expected or not np.isfinite(float(r["Y"])):
            raise ValueError("duplicate, wrong phase, rejected action or invalid return")
        expected.remove(key)
        result[key] = float(r["Y"])
    if expected:
        raise ValueError("incomplete outcome table")
    return result


def comparison(states, selection, check, cfg):
    result, details, reversals = [], [], []
    sources = {"selection":selection, "check":check}
    for state in states:
        e, winner = state["episode_id"], state["selected"]
        allowed = actions(state)
        row = dict(state)
        means = {}
        for phase, values in sources.items():
            trials = cfg[phase+"_trials"]
            part = {a:[values[e,a,t] for t in trials] for a in allowed}
            avg = {a:fmean(v) for a,v in part.items()}
            means[phase] = avg
            for a,v in part.items():
                details.append(dict(episode_id=e,phase=phase,action=a,mean_Y=avg[a],sd_Y=stdev(v)))
            for m in METHODS:
                row[phase+"_"+m] = avg[winner]-avg[state[m]] if winner else None
            row[phase+"_best"] = min(row[phase+"_"+m] for m in METHODS) if winner else None
            row[phase+"_ties"] = sum(v==max(avg.values()) for v in avg.values()) if avg else None
        row["eligible"] = bool(winner and min(row["selection_best"],row["check_best"])>cfg["minimum_gain"])
        row["outperformed_on_check"] = bool(winner and means["check"][winner]<max(means["check"].values()))
        for a,b in combinations(allowed,2):
            x,y = (means[p][a]-means[p][b] for p in ("selection","check"))
            reversals.append(dict(episode_id=e,a=a,b=b,selection_gap=x,check_gap=y,
                                  tie=x==0 or y==0,reversal=x*y<0))
        result.append(row)
    return result, details, reversals


def verify_physical(src, states, phase, cfg, env):
    trials = cfg[phase+"_trials"]
    expected = {}
    for s in states:
        if s["missing"]=="True":
            continue
        e = s["episode_id"]
        for t in trials:
            force = np.load(src/e/f"force_{t}.npy")
            np.testing.assert_array_equal(force,forces(int(e.split("_")[-1]),t,cfg["external_force_n"]))
            for a in MENU if phase=="selection" else actions(s):
                expected[e,a,t] = a in actions(s)
    physical = rows(src/f"{phase}_physical.csv")
    for r in physical:
        e,a,t = r["episode_id"],r["first"],int(r["trial"])
        allowed = expected.pop((e,a,t))
        if r["phase"]!=phase or str(allowed)!=r["allowed"]:
            raise ValueError("screen membership changed")
        if allowed:
            trace = np.load(src/e/f"{t}_{a}.npy")[80:480]
        else:
            trace = np.load(src/"rejected"/f"{e}_{t}_{a}.npy")
        stats = peaks(trace,env)
        if any(str(value)!=r[k] for k,value in stats.items()):
            raise ValueError("peak mismatch")
        r.update(stats,allowed=allowed)
    if expected:
        raise ValueError("missing physical trace")
    return physical


def review(src, cfg, out):
    env, _, _, _ = inputs(cfg)
    families = design(cfg)
    if families != json.loads((src/"plan.json").read_bytes())["families"]:
        raise ValueError("unregistered families")
    events = rows(src/"events.csv")
    if [e["event"] for e in events]!=["started","registered","states_frozen","choices_frozen","completed"]:
        raise ValueError("invalid freeze sequence")
    for event, name in zip(events[1:4],("protocol.md","states.csv","selected.csv")):
        if event["detail"]!=_sha256(src/name):
            raise ValueError("freeze digest mismatch")
    states = rows(src/"states.csv")
    if [s["episode_id"] for s in states]!=[f["group_id"] for f in families]:
        raise ValueError("changed population")
    values, screens = {}, []
    by_id = {s["episode_id"]:s for s in states}
    for phase in ("selection","check"):
        data = rows(src/f"{phase}_outcomes.csv")
        for r in data:
            r.update(trial=int(r["trial"]),Y=float(r["Y"]))
        values[phase] = index(states,data,phase,cfg[phase+"_trials"])
        if phase=="selection":
            select(states,data,cfg["selection_trials"])
            if states!=rows(src/"selected.csv"):
                raise ValueError("selection mismatch")
        physical = verify_physical(src,states,phase,cfg,env)
        for group in ("all","regular","edge","flat","slope","arc"):
            part = [r for r in physical if group in ("all",by_id[r["episode_id"]]["shape"],
                                                       by_id[r["episode_id"]]["level"])]
            screens.append(dict(phase=phase,group=group,**confusion(part)))
    result, details, pairs = comparison(states,values["selection"],values["check"],cfg)
    save(out/"independent_recheck.csv",result)
    save(out/"action_stats.csv",details)
    save(out/"order.csv",pairs)
    save(out/"screen_confusion.csv",screens)
    gains = []
    for group in ("all","regular","edge","flat","slope","arc","multiple"):
        part = [r for r in result if group in ("all",r["shape"],r["level"])
                or (group=="multiple" and int(r["count"])>1)]
        for m in (*METHODS,"best"):
            gains.append(dict(group=group,method=m,**interval(part,"check_"+m,cfg)))
    save(out/"gains.csv",gains)
    n = Counter(int(r["count"]) for r in states)
    return dict(parents=len(states),missing=sum(s["missing"]=="True" for s in states),
                empty=n[0],single=n[1],multiple=len(states)-n[0]-n[1],
                empty_above_limit=n[0]/len(states)>cfg["max_empty_rate"],
                eligible=sum(r["eligible"] for r in result),
                reversals=sum(r["reversal"] for r in pairs),pairs=len(pairs),
                ties=sum(r["tie"] for r in pairs),
                switch=sum(r["outperformed_on_check"] for r in result),
                training=False,action_release=False)


def run():
    with record_run("surface_gate_review",CONFIG) as rec:
        src = ROOT/"outputs"/"surface_gate"/rec.parameters["source"]
        cfg = archive(src,rec.parameters["source_hash"],"surface_gate")["parameters"]
        rec.summary.update(review(src,cfg,rec.path))
    return rec.path


if __name__=="__main__":
    print(run())
