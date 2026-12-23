"""Read-only T40 accounting, one count per reset pair, no formal data."""
import csv
import json
from collections import Counter
from statistics import mean, stdev

import numpy as np

from .records import ROOT

RUN = ROOT/"outputs/physical_pilot/20261223T011238_974292Z_27fa85f17010"


def report(root):
    manifest = json.loads((root/"manifest.json").read_bytes())
    if manifest["status"]!="completed" or manifest["stage"]!="physical_pilot":
        raise ValueError("completed development pilot required")
    def read(name):
        with (root/(name+".csv")).open(newline="") as stream:
            return list(csv.DictReader(stream))
    episodes, decisions, pairs = map(read, ("episodes","decisions","pairs"))
    plan = {f["group_id"]:task for task,f in json.loads((root/"plan.json").read_bytes())}
    expected = {(g,m) for g in plan for m in ("B1","B2")}
    if (Counter(plan.values())!={"peg":20,"surface":12,"placement":12}
            or Counter(p["group_id"] for p in pairs)!=Counter(plan.keys())
            or Counter((e["group_id"],e["method"]) for e in episodes)!=Counter(expected)
            or any(e["split_role"]!="development" or plan[e["group_id"]]!=e["task"]
                   for e in episodes+decisions)
            or any(plan[p["group_id"]]!=p["task"] for p in pairs)
            or Counter(d["episode_id"] for d in decisions)!=Counter(
                {e["episode_id"]:int(e["decisions"]) for e in episodes})):
        raise ValueError("pilot denominator mismatch")
    for task in sorted(set(plan.values())):
        ps = [p for p in pairs if p["task"]==task]
        ds = [d for d in decisions if d["task"]==task]
        print(task,len(ps),Counter(p["stratum"] for p in ps))
        print("common / changed",sum(int(p["shared_prefixes"]) for p in ps),
              sum(int(p["changed_sets"]) for p in ps))
        print("divergence",[(p["group_id"],p["first_disagreement"]) for p in ps
                            if p["first_disagreement"]!=""])
        for key in ("delta_ph","delta_current","delta_overload","delta_qualified"):
            diffs = [float(p[key]) for p in ps]
            print(key,mean(diffs),stdev(diffs))
        for method in ("B1","B2"):
            es = [e for e in episodes if e["task"]==task and e["method"]==method]
            times = [sum(float(d[k+"_ms"]) for k in ("observation","screen","rank"))
                     for d in ds if d["method"]==method]
            print(method,Counter(e["exit_reason"] for e in es),
                  "ph",mean(float(e["ph"]) for e in es),"overload",sum(e["overload"]=="True" for e in es),
                  "decisions",len(times),"ms",np.percentile(times,[50,95,100]) if times else None)


if __name__=="__main__":
    report(RUN)
