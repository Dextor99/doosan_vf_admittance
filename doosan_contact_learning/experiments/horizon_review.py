"""Post hoc screen replay on B2 views only. No counterfactual outcomes."""
import csv
import json
from collections import Counter
from statistics import mean

from . import episode
from .pilot_report import RUN
from .records import ROOT, _sha256

SOURCE = ROOT/"outputs/peg_horizon/20261223T012000_867850Z_62255894c4b4"


def replay(rows, views, context):
    first = None
    changed = 0
    for i,(row,view) in enumerate(zip(rows,views,strict=True)):
        a,b = (episode.screen("peg",m,view,context,i) for m in ("B1","B2"))
        left, right = a.choose(view,context,"B1"), b.choose(view,context,"B2")
        if (i!=int(row["index"]) or (right or "")!=row["choice"]
                or b.rejected!=json.loads(row["rejected"]) or not b.commands.keys()<=a.commands.keys()):
            raise ValueError("B2 decision or screen mismatch")
        changed += a.commands.keys()!=b.commands.keys()
        if left!=right and first is None:
            first = (i,left,right)
    return changed,first


def review():
    meta = json.loads((SOURCE/"manifest.json").read_bytes())
    summary = json.loads((SOURCE/"summary.json").read_bytes())
    if (meta["status"]!="completed" or summary["parent"]!=RUN.name
            or summary["plan_sha256"]!=_sha256(RUN/"plan.json")
            or any(summary[k] is not False for k in ("formal","training","action_release"))):
        raise ValueError("unverified development run")
    for name, digest in meta["source_sha256"].items():
        if _sha256(ROOT/name)!=digest:
            raise ValueError(f"source changed: {name}")
    with (SOURCE/"episodes.csv").open() as f, (SOURCE/"decisions.csv").open() as g:
        eps, ds = list(csv.DictReader(f)),list(csv.DictReader(g))
    if ([e["group"] for e in eps]!=[f"mouth_dev_{401000+i}" for i in range(20)]
            or len(ds)!=summary["decisions"] or {r["group"] for r in ds}!={e["group"] for e in eps}):
        raise ValueError("incomplete pilot")
    context = next(episode.cases(json.loads((SOURCE/"config.json").read_bytes()))).context
    reasons = Counter()
    for ep in eps:
        group = ep["group"]
        rows = [r for r in ds if r["group"]==group]
        if (rows[-1]["exit"]!=ep["exit"] or any(r["exit"] for r in rows[:-1])
                or sum(bool(r["executed"]) for r in rows)!=int(ep["segments"])):
            raise ValueError("incorrect termination")
        if ep["exit"]=="empty":
            rejected = json.loads(rows[-1]["rejected"])
            reasons[rejected["advance_1_zero"],rejected["retreat"]]+=1
        views = json.loads((SOURCE/(group+".json")).read_bytes())
        ep["changed"],ep["first"] = replay(rows,views,context)
        print(group,ep["segments"],ep["exit"],ep["changed"],ep["first"])
    print("exits",summary["exits"],"empty reasons",reasons)
    print("decisions",len(ds),"executions",Counter(r["executed"] for r in ds))
    print("changed sets",sum(e["changed"] for e in eps),"different suggestions",
          sum(e["first"] is not None for e in eps))
    for key in ("matched_segments","segments","start_gap_m","end_gap_m","lateral_shift_m",
                "ph","final_depth_m","final_hold_s"):
        values = [float(e[key]) for e in eps]
        print(key,min(values),mean(values),max(values))


if __name__=="__main__":
    review()
