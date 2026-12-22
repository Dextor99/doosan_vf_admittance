"""T32a read-only evidence review. Force repeats are nested in states."""
from collections import Counter, defaultdict
from math import isfinite
from statistics import fmean, stdev

from .gate import METHODS
from .gate_review import compare, interval, paired
from .peg_dual import save
from .recheck import archive, inputs, rows
from .records import ROOT, record_run

CONFIG = ROOT/"configs"/"recheck_review.json"
ADVANCE = "advance_1_zero"


def aggregate(states, outcomes, trials):
    expected = {(eid, a, t) for eid, s in states.items()
                for a in filter(None, s["allowed"].split("|")) for t in trials}
    values = defaultdict(dict)
    for r in outcomes:
        e, a, t = r["episode_id"], r["first"], int(r["trial"])
        y = float(r["Y"])
        if (r["phase"] != "reserved" or (e, a, t) not in expected or not isfinite(y)
                or r["group_id"] != states[e]["group_id"]):
            raise ValueError("unexpected recheck outcome")
        expected.remove((e, a, t))
        values[e, a][t] = (y, r["first_ok"] == "True", r["exit"])
    if expected:
        raise ValueError("missing recheck outcome")
    means = {k:fmean(v[0] for v in part.values()) for k, part in values.items()}
    details = []
    for e, s in states.items():
        if (e, ADVANCE) not in values or (e, "retreat") not in values:
            continue
        for t in trials:
            a, b = (values[e, name][t] for name in (ADVANCE, "retreat"))
            details.append(dict(episode_id=e, block=s["block"], trial=t, gap=a[0]-b[0],
                                both_ok=a[1] and b[1], exits_differ=a[2] != b[2],
                                advance_exit=a[2], retreat_exit=b[2]))
    return means, details


def r2_table(records):
    table = []
    for mode in ("mouth", "inside"):
        for subset in ("all", "supported", "wrong", "undecided", "correct"):
            part = [r for r in records if r["mode"] == mode and (subset == "all"
                    or (subset == "supported" and r["supported"] == "True") or r["prior"] == subset)]
            table.append(dict(mode=mode, subset=subset, n=len(part),
                              **{k:sum(r[k] == "True" for r in part) for k in ("tie", "wrong", "reversal")}))
    return table


def run():
    with record_run("recheck_review", CONFIG) as rec:
        def load(stage):
            name, digest = rec.parameters[stage]
            folder = ROOT/"outputs"/stage/name
            return folder, archive(folder, digest, stage)["parameters"]

        path, cfg = load("recheck")
        old, r2 = load("recheck_pairs")
        probe, pc = load("recheck_probe")
        src, base = inputs(cfg)
        if cfg != r2 or pc["source"] != path.name or pc["source_hash"] != rec.parameters["recheck"][1]:
            raise ValueError("incompatible archive")
        frozen = rows(src/"selected.csv")
        if frozen != rows(path/"selected.csv"):
            raise ValueError("changed choices")
        states = {s["episode_id"]:s for s in frozen}
        selection = {(r["episode_id"], r["action"]):float(r["mean_Y"]) for r in rows(src/"action_means.csv")}
        outcomes = rows(path/"outcomes.csv")
        means, details = aggregate(states, outcomes, cfg["trials"])
        results = compare(states, selection, means, base)
        for row in results:
            e = row["episode_id"]
            gaps = [r["gap"] for r in details if r["episode_id"] == e]
            if gaps:
                initial = selection[e, ADVANCE]-selection[e, "retreat"]
                row.update(initial_gap=initial, reserved_gap=fmean(gaps), gap_sd=stdev(gaps),
                           opposite=sum(g*initial < 0 for g in gaps), ties=gaps.count(0.))
        pairs = paired(states, rows(src/"distances.csv"), selection, means)
        dest = rec.path
        save(dest/"independent_recheck.csv", results)
        save(dest/"trial_gaps.csv", details)
        save(dest/"matched_review.csv", pairs)
        save(dest/"r2_review.csv", r2_table(rows(old/"reversals.csv")))
        probes = rows(probe/"probes.csv")
        original = {r["episode_id"]:r for r in probes if r["factor"] == "original"}
        for r in probes:
            ref = original[r["episode_id"]]
            r["set_changed"] = r["allowed"] != ref["allowed"]
            if r["gap"]:
                r["delta_gap"] = float(r["gap"])-float(ref["gap"])
                r["reversed"] = float(r["gap"])*float(ref["gap"]) < 0
        save(dest/"sensitivity.csv", probes)
        physical = rows(path/"physical.csv")
        rec.summary.update(states=len(states), branches=len(outcomes),
                           gains={m:interval(results, "check_"+m, base) for m in METHODS},
                           eligible=sum(r["eligible"] for r in results),
                           exit=dict(Counter(r["exit"] for r in outcomes)),
                           first_violations=sum(r["actual_ok"] == "False" for r in physical),
                           grid_misses=sum(r["actual_ok"] == "False" and r["grid_ok"] == "True" for r in physical),
                           pairs=dict(Counter(r["check"] for r in pairs)),
                           both_ok=sum(r["both_ok"] for r in details),
                           diverged=sum(r["both_ok"] and r["exits_differ"] for r in details),
                           training=False, action_release=False)
    return rec.path


if __name__ == "__main__":
    print(run())
