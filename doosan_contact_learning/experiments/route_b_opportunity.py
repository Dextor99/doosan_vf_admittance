"""Descriptive within-parent comparisons. No fitting or decision-time access to outcomes."""
from collections import defaultdict
from itertools import combinations, permutations
from math import isfinite
from statistics import mean

from .check_v53 import read, verify
from .identify import checked
from .peg_dual import save
from .records import ROOT, record_run


def flag(x):
    if x not in ("True","False"):
        raise ValueError("missing binary observation")
    return x=="True"


def audit(task,states,screen,branches):
    parents = {s["group_id"]:s for s in states}
    if len(parents)!=len(states):
        raise ValueError("duplicated parent")
    trials = set(range(4 if task=="P" else 1))
    first,observed = {},{}
    for r in screen:
        key = r["group_id"],r["action"],int(r.get("trial",0))
        if key in first or key[0] not in parents or key[2] not in trials:
            raise ValueError("unexpected screen key")
        first[key] = flag(r["allowed"]),flag(r["actual_ok"])
    for r in branches:
        key = r["group_id"],r["action" if task=="S" else "first"],int(r.get("trial",0))
        if key in observed or not isfinite(float(r["Y"])) or not isfinite(float(r["p1"])):
            raise ValueError("ambiguous outcome")
        observed[key] = float(r["Y"]),float(r["p1"]),flag(r["constrained" if task=="I" else "completed"])
    if set(observed)!={k for k,v in first.items() if v[0]}:
        raise ValueError("missing allowed branch or fabricated rejected label")
    actions,groups,pairs = [],[],[]
    for g,s in parents.items():
        menu = {a for group,a,_ in first if group==g}
        if not menu or any((g,a,t) not in first for a in menu for t in trials):
            raise ValueError("missing screen")
        allowed = sorted(a for a in menu if first[g,a,0][0])
        if len(allowed)!=int(s["count" if task=="P" else "allowed"]) or any(
                first[g,a,t][0]!=(a in allowed) for a in menu for t in trials):
            raise ValueError("menu changed across trials")
        y = {}
        for a in allowed:
            y[a] = mean(observed[g,a,t][0] for t in trials)
            actions.append(dict(task=task,parent=g,action=a,mean_Y=y[a],n=len(trials),
                                ok=sum(first[g,a,t][1] for t in trials),
                                reached=sum(observed[g,a,t][2] for t in trials)))
        local = []
        for a,b in combinations(allowed,2):
            for t in sorted(trials):
                ya,pa,ea = observed[g,a,t]
                yb,pb,eb = observed[g,b,t]
                safe = first[g,a,t][1] and first[g,b,t][1]
                local.append(dict(task=task,parent=g,a=a,b=b,trial=t,both_first_ok=safe,
                                  delta_p1=pa-pb,delta_Y=ya-yb,endpoint_split=ea!=eb,
                                  early_reversal=(pa-pb)*(int(ea)-int(eb)) < -1e-12))
        pairs.extend(local)
        row = dict(task=task,parent=g,allowed=len(allowed),
                   split=any(p["both_first_ok"] and p["endpoint_split"] for p in local),
                   reversal=any(p["both_first_ok"] and p["early_reversal"] for p in local))
        if y:
            choices = [s[k] for k in ("G","B2","lookahead" if task=="P" else "P")]
            if not set(choices)<=y.keys():
                raise ValueError("baseline outside allowed menu")
            row.update(spread=max(y.values())-min(y.values()),same_choice=len(set(choices))==1,
                       gap_B2=max(y.values())-y[s["B2"]],
                       gap_best=max(y.values())-max(y[a] for a in choices))
        groups.append(row)
    return actions,groups,pairs


def fixed_order(actions):
    """Hindsight best state-independent priority list given the observed masks."""
    menus = defaultdict(dict)
    for row in actions:
        menus[row["parent"]][row["action"]] = row["mean_Y"]
    if not menus:
        return "",None
    names = sorted(set().union(*menus.values()))
    def regret(order):
        return mean(max(menu.values())-menu[next(k for k in order if k in menu)] for menu in menus.values())
    loss,order = min((regret(order),order) for order in permutations(names))
    return "|".join(order),loss


def run():
    with record_run("route_b_opportunity",ROOT/"configs/route_b_opportunity.json") as rec:
        data = defaultdict(list)
        for task,(name,digest) in rec.parameters["sources"].items():
            path = ROOT/"outputs"/name
            checked(path/"manifest.json",digest)
            verify(path,name.split("/")[0])
            a,g,p = audit(task,read(path/"states.csv"),read(path/("selection_physical.csv" if task=="P" else "screen.csv")),
                          read(path/{"P":"branch_outcomes.csv","S":"branches.csv","I":"outcomes.csv"}[task]))
            data["actions"].extend(a)
            data["parents"].extend(g)
            data["pairs"].extend(p)
            valid = [r for r in g if r["allowed"]]
            order,loss = fixed_order(a)
            data["comparison"].append(dict(task=task,priority=order,fixed_gap=loss,parents=len(g),multi=sum(r["allowed"]>=2 for r in g),
                empty=len(g)-len(valid),actions=len(a),trials=sum(r["n"] for r in a),
                split=sum(r["split"] for r in g),reversal=sum(r["reversal"] for r in g),
                same=sum(r["same_choice"] for r in valid),
                mean_gap_B2=mean(r["gap_B2"] for r in valid) if valid else None,
                max_gap_best=max((r["gap_best"] for r in valid),default=None)))
        for name,rows in data.items():
            save(rec.path/(name+".csv"),rows)
        rec.summary.update(training=False,formal=False,action_release=False)
    print(rec.path)


if __name__=="__main__":
    run()
