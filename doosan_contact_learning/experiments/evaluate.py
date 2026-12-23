"""T42 readiness audit on T40 outputs only. Never opens formal data."""
import csv
import json

from .pilot_report import RUN, report


def blockers(pairs, episodes):
    for task in ("peg","surface","placement"):
        selected = [p for p in pairs if p["task"]==task]
        reasons = ["T41 unsigned", "effect margins and sample plan missing"]
        if not any(p["first_disagreement"]!="" for p in selected):
            reasons.append("no execution disagreement")
        if not any(e["overload"]=="True" for e in episodes if e["task"]==task):
            reasons.append("no overload exit")
        if task=="peg":
            reasons.append("partial horizon")
        yield task,reasons


def audit():
    report(RUN)
    with (RUN/"pairs.csv").open() as f, (RUN/"episodes.csv").open() as g:
        pairs, episodes = list(csv.DictReader(f)),list(csv.DictReader(g))
    # Countercheck the pilot's paired outcomes before citing a zero-effect result.
    indexed = {(e["group_id"],e["method"]):e for e in episodes}
    for p in pairs:
        a,b = (indexed[p["group_id"],m] for m in ("B1","B2"))
        for key in ("ph","current","qualified","overload"):
            parse = float if key in ("ph","current") else {"True":1,"False":0}.__getitem__
            if parse(b[key])-parse(a[key])!=float(p["delta_"+key]):
                raise ValueError("inconsistent paired outcome")
    return dict(pilot=RUN.name, formal=False, holdout_opened=False,
                blocked=dict(blockers(pairs,episodes)))


if __name__=="__main__":
    print(json.dumps(audit(),indent=2))
