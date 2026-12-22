"""T27. Freeze online decisions before reading the separate T24a outcome table."""
from collections import Counter
import csv
import json

from policy.baselines import compare
from policy.candidates import propose
from policy.envelope import Bounds
from tasks.task import describe
from . import candidates
from .identify import checked
from .peg_dual import save
from .records import ROOT, record_run, _sha256

CONFIG = ROOT/"configs"/"baselines.json"


def evaluate(cfg, rows):
    path = ROOT/"outputs"/"peak_audit"/cfg["audit_run"]/"decisions.csv"
    with checked(path, cfg["audit_decisions_sha256"]).open() as f:
        truth = {(r["group_id"], r["action"]): r["actual_ok"] == "True"
                 for r in csv.DictReader(f) if r["method"] == "M1"}
    aliases = {"advance_1_zero": "+z", "retreat": "-z"}
    for r in rows:
        if r["task_id"] == "peg" and r["action_id"] in aliases:
            ok = truth[r["group_id"], aliases[r["action_id"]]]
            yield dict(r, actual_ok=ok, false_pass=r["allowed"] and not ok,
                       false_reject=not r["allowed"] and ok)


def run():
    with record_run("baselines", CONFIG) as rec:
        cfg = rec.parameters
        menu = json.loads(checked(candidates.CONFIG, cfg["candidates_sha256"]).read_bytes())
        if cfg["scale_m"]["peg"] != menu["peg"]["clearance_m"]:
            raise ValueError("peg scale differs from nominal clearance")
        states, rows = [], []
        for task, eid, gid, view, peg in candidates.cases(menu):
            desc = describe(task)
            key = dict(schema_version=1, run_id=rec.path.name, task_id=task, episode_id=eid,
                       group_id=gid, split_role="diagnostic" if peg else "debug",
                       source_run_id=menu["diagnostic_run"] if peg else "route_b_debug_v1",
                       frame=desc.frame, reference_point=desc.reference_point, action_release=False)
            methods = compare(task, menu, view, propose(task, menu), peg, cfg)
            state = dict(key, modes="|".join(methods[1].result.modes))
            for method in methods:
                name = method.method
                ids = sorted(c.action.action_id for c in method.result.allowed)
                state[name+"_allowed"] = "|".join(ids)
                state[name+"_status"] = method.status
                state[name+"_choice"] = method.choice
                scores = {s.action_id: (i, s) for i, s in enumerate(method.scores, 1)}
                for c in method.result.checks:
                    aid = c.action.action_id
                    item = dict(key, method=name, action_id=aid, allowed=c.allowed,
                                reasons="|".join(c.reasons), chosen=aid == method.choice,
                                **dict(zip(("margin_"+k for k in Bounds._fields), c.margins)))
                    if aid in scores:
                        pos, s = scores[aid]
                        item.update(rank=pos, progress=s.progress, correction=s.correction,
                                    residual=s.residual, margin=s.margin, score=s.value)
                    rows.append(item)
            b1, b2, g = methods
            state.update(set_changed=state["B1_allowed"] != state["B2_allowed"],
                         choice_changed=b1.choice != b2.choice,
                         ranking_changed=tuple(s.action_id for s in b2.scores) !=
                         tuple(s.action_id for s in g.scores))
            states.append(state)
        save(rec.path/"states.csv", states)
        save(rec.path/"scores.csv", rows)
        rec.event("decisions_frozen", _sha256(rec.path/"scores.csv"))
        audit = list(evaluate(cfg, rows))
        save(rec.path/"audit.csv", audit)
        peg_states = [s for s in states if s["task_id"] == "peg"]
        rec.summary.update(action_release=False, physical_executions=0, version=cfg["version"],
                           states=len(peg_states), debug_exits=len(states)-len(peg_states),
                           **{k: sum(s[k] for s in peg_states)
                              for k in ("set_changed", "choice_changed", "ranking_changed")})
        for method in ("B1", "B2", "G"):
            part = [r for r in audit if r["method"] == method]
            if len(part) != 84:
                raise ValueError("incomplete supported-action audit")
            rec.summary[method] = dict(status=dict(Counter(s[method+"_status"] for s in peg_states)),
                                       **{k: sum(r[k] for r in part)
                                          for k in ("allowed", "actual_ok", "false_pass", "false_reject")})
    return rec.path


if __name__ == "__main__":
    print(run())
