"""T32 read-only analysis of a completed frozen gate run."""
import argparse
from collections import Counter, defaultdict
import csv
import json
import os
from pathlib import Path

import numpy as np

from .gate import CONFIG, METHODS, select, validate
from .identify import checked
from .peg_dual import save
from .records import ROOT, record_run, _sha256


def ratio(x, n):
    return x/n if n else None


def confusion(rows):
    """One action under one common disturbance is one observation."""
    n = len(rows)
    passed = sum(r["allowed"] for r in rows)
    good = sum(r["actual_ok"] for r in rows)
    fp = sum(r["allowed"] and not r["actual_ok"] for r in rows)
    fn = sum(not r["allowed"] and r["actual_ok"] for r in rows)
    missed = [r for r in rows if r["grid_ok"] and not r["actual_ok"]]
    return dict(n=n, passed=passed, rejected=n-passed, actual_ok=good, false_pass=fp,
                false_pass_rate=ratio(fp, passed), false_reject=fn, false_reject_rate=ratio(fn, good),
                good_in_rejected=ratio(fn, n-passed), between_samples=len(missed),
                between_passed=sum(r["allowed"] for r in missed))


def interval(rows, field, cfg):
    blocks = defaultdict(list)
    for r in rows:
        blocks[r["block"]].append(r[field])
    units = [(sum(xs), len(xs)) for xs in ([x for x in values if x is not None]
                                          for values in blocks.values())]
    sums, sizes = np.array(units).T
    if not sizes.sum():
        return dict(n=0, mean=None, low=None, high=None)
    draws = np.random.default_rng(cfg["seed"]).integers(len(units), size=(cfg["bootstrap_draws"], len(units)))
    counts = sizes[draws].sum(axis=1)
    values = sums[draws].sum(axis=1)[counts > 0]/counts[counts > 0]
    low, high = np.quantile(values, [.025, .975])
    return dict(n=int(sizes.sum()), mean=float(sums.sum()/sizes.sum()), low=float(low), high=float(high))


def paired(states, pairs, means, checks):
    out = []
    for p in pairs:
        a, b = (p["episode_"+k] for k in ("a", "b"))
        left, right = (set(filter(None, states[e]["allowed"].split("|"))) for e in (a, b))
        common = sorted(left & right)
        r = dict(block=p["block"], kind=p["kind"], matched=not p["reason"], episode_a=a, episode_b=b,
                 set_changed=left != right, shared="|".join(common), shared_n=len(common))
        for label, values in (("selection", means), ("check", checks)):
            result = "unmatched" if p["reason"] else "insufficient"
            if not p["reason"] and len(common) >= 2:
                if len(common) != 2:
                    raise ValueError("unexpected domain expansion")
                gaps = [values[e, common[0]]-values[e, common[1]] for e in (a, b)]
                result = "tie" if 0. in gaps else "reversed" if gaps[0]*gaps[1] < 0 else "same"
                r.update({label+"_gap_a": gaps[0], label+"_gap_b": gaps[1]})
            r[label] = result
        out.append(r)
    return out


def compare(states, means, checks, cfg):
    expected = {(eid, a) for eid, s in states.items() for a in s["allowed"].split("|") if a}
    if set(means) != expected or set(checks) != expected:
        raise ValueError("missing or extraneous outcome")
    results = []
    for eid, state in states.items():
        winner = state["selected"]
        if not winner:
            if state["allowed"]:
                raise ValueError("missing frozen winner")
            row = dict(state, selected_Y=None, gain=None, eligible=False)
            for method in METHODS:
                for name in ("selection", "check"):
                    row[name+"_"+method] = None
            results.append(row)
            continue
        row = dict(state, selected_Y=checks[eid, winner])
        for method in METHODS:
            action = state[method]
            for name, table in (("selection", means), ("check", checks)):
                row[name+"_"+method] = table[eid, winner]-table[eid, action] if action else None
        valid = all(state[m] for m in METHODS)
        row["gain"] = min(row["check_"+m] for m in METHODS) if valid else None
        row["eligible"] = valid and min(row[name+"_"+m] for name in ("selection", "check")
                                       for m in METHODS) > cfg["minimum_gain"]
        results.append(row)
    return results


def plot(folder, source, cfg, pairs, summary, states):
    os.environ.setdefault("MPLCONFIGDIR", str(ROOT/".tmp"/"matplotlib"))
    from matplotlib import font_manager, rc_context
    from matplotlib.figure import Figure
    font = next(f.name for f in font_manager.fontManager.ttflist if f.name.startswith("Noto Sans CJK"))
    matching = ROOT/"outputs"/"matching"/cfg["matching_run"]
    meta = json.loads(checked(matching/"manifest.json", cfg["matching_sha256"]).read_bytes())
    pair = next(r for r in pairs if r["kind"] == "history" and r["matched"])
    colors = ("#007668", "#b44820")
    with rc_context({"font.family": font, "axes.unicode_minus": False, "axes.spines.top": False,
                     "axes.spines.right": False, "axes.grid": True, "grid.alpha": .2}):
        fig = Figure(figsize=(8, 4.2), layout="constrained")
        ax = fig.subplots()
        for side, color in zip("ab", colors):
            eid = pair["episode_"+side]
            name = eid+"/visible.json"
            wrist = json.loads(checked(matching/name, meta["artifact_sha256"][name]).read_bytes())["wrist"]
            force = np.linalg.norm([v["wrench"][:3] for v in wrist["values"]], axis=1)
            ax.plot(1000*np.array(wrist["relative_s"]), 1000*force, "o-", color=color, label=eid)
        ax.set(xlabel="相对决策时刻 (ms)", ylabel="腕力模长 (mN)", title="视觉近似、当前力矩匹配的唯一历史对   ·   "+pair["block"])
        ax.legend()
        fig.savefig(folder/"history.png", dpi=150)
        eid = pair["episode_a"]
        fig = Figure(figsize=(9, 4.3), layout="constrained")
        axes = fig.subplots(1, 2)
        trial = cfg["selection_trials"][0]
        for action, title, color in zip(("advance_1_zero", "retreat"), ("先推进", "先回退"), colors):
            traces = np.load(source/eid/f"{trial}_{action}.npy")
            t = np.vstack((traces[:, :-1].reshape(-1, traces.shape[-1]), traces[-1,-1]))
            ms = (t[:, 0]-1200)*.25
            axes[0].plot(ms, (t[:, 2]-t[0, 2])*1e6, label=title, color=color)
            axes[1].plot(ms, np.hypot(t[:, 13], t[:, 14])*1000, label=title, color=color)
        for ax, ylabel in zip(axes, ("相对初始插深 (µm)", "弯矩 (mN·m)")):
            ax.axvline(100, color="#888888", ls="--")
            ax.set(xlabel="分叉后时间 (ms)", ylabel=ylabel)
            ax.legend()
        fig.suptitle(eid+"   ·   扰动 0，虚线后由 B2 续行")
        fig.savefig(folder/"actions.png", dpi=150)
        fig = Figure(figsize=(8.6, 3.8), layout="constrained")
        ax = fig.subplots()
        for i, method in enumerate(METHODS):
            x = summary[method]
            if x["n"]:
                ax.plot([x["low"], x["high"]], [i,i], lw=3, color=colors[0])
                ax.scatter(x["mean"], i, s=55, color=colors[0])
                ax.annotate(f'{x["mean"]:+.4f}  [{x["low"]:+.4f}, {x["high"]:+.4f}]',
                            (x["mean"], i), xytext=(8, 9), textcoords="offset points")
        ax.axvline(0, color="#555555", lw=1)
        ax.axvline(cfg["minimum_gain"], color=colors[1], ls="--", label="开发阈值 +0.02")
        ax.set(yticks=range(3), yticklabels=["G", "B2", "短时前瞻"], ylim=(-.65,2.6),
               xlabel="冻结选优动作的复测收益减基线收益", title="新外力 4   ·   状态平均差与区组重采样 95% 区间")
        lo, hi = ax.get_xlim()
        ax.set_xlim(min(-.01, lo), max(.05, hi*1.8))
        ax.legend(loc="lower right")
        fig.savefig(folder/"gain.png", dpi=150)


def run(source):
    source = source.resolve()
    with record_run("gate_review", CONFIG) as rec:
        cfg = rec.parameters
        validate(cfg)
        meta = json.loads((source/"manifest.json").read_bytes())
        if meta["stage"] != "gate" or meta["status"] != "completed" or meta["parameters"] != cfg:
            raise ValueError("wrong source run")
        for name, expected in meta["artifact_sha256"].items():
            checked(source/name, expected)

        def read(name):
            with (source/name).open() as f:
                return list(csv.DictReader(f))

        events = {e["event"]: e["detail"] for e in read("events.csv")}
        if events["choices_frozen"] != _sha256(source/"selected.csv"):
            raise ValueError("selection digest mismatch")
        states = {s["episode_id"]: s for s in read("selected.csv")}
        original = read("states.csv")
        outcomes = read("branch_outcomes.csv")
        for r in outcomes:
            r.update(trial=int(r["trial"]), Y=float(r["Y"]))
        action_means = select(original, outcomes, cfg["selection_trials"])
        if original != list(states.values()) or len(states) != 60:
            raise ValueError("selection not reproducible")
        means = {(r["episode_id"], r["action"]): r["mean_Y"] for r in action_means}
        check_rows = read("check_outcomes.csv")
        checks = {(r["episode_id"], r["first"]): float(r["Y"]) for r in check_rows}
        if len(checks) != len(check_rows) or any(r["phase"] != "check" or
                int(r["trial"]) not in cfg["check_trials"] or not np.isfinite(float(r["Y"])) for r in check_rows):
            raise ValueError("invalid recheck")
        paired_rows = paired(states, read("distances.csv"), means, checks)
        comparisons = compare(states, means, checks, cfg)
        save(rec.path/"pair_review.csv", paired_rows)
        save(rec.path/"independent_recheck.csv", comparisons)
        physical = read("selection_physical.csv")
        for r in physical:
            for k in ("allowed", "grid_ok", "actual_ok"):
                if r[k] not in ("True", "False"):
                    raise ValueError("invalid screen record")
                r[k] = r[k] == "True"
            r["domain"] = r["action"] in ("advance_1_zero", "retreat")
        ids = {(r["episode_id"], int(r["trial"]), r["action"]) for r in physical}
        if len(ids) != 2640 or len(physical) != len(ids) or ids != {
                (r["episode_id"], t, r["action"]) for r in read("screen.csv") for t in cfg["selection_trials"]}:
            raise ValueError("incomplete screen table")
        matrices = []
        for mode in ("all", "mouth", "inside"):
            for subset in ("all11", "supported2", "outside9"):
                part = [r for r in physical if mode in ("all", r["mode"]) and
                        (subset == "all11" or r["domain"] == (subset == "supported2"))]
                matrices.append(dict(mode=mode, subset=subset, **confusion(part)))
        save(rec.path/"screen_confusion.csv", matrices)
        summary = {m: interval(comparisons, "check_"+m, cfg) for m in METHODS}
        counts = Counter(int(s["count"]) for s in states.values())
        rec.summary.update(source=source.name, source_sha256=_sha256(source/"manifest.json"),
                           states=len(states), empty=counts[0], single=counts[1], multiple=counts[2],
                           missing=sum(s["missing"] == "True" for s in states.values()),
                           empty_above_limit=counts[0]/len(states) > cfg["max_empty_rate"],
                           gain=summary, eligible=sum(r["eligible"] for r in comparisons),
                           pair_selection=dict(Counter(r["selection"] for r in paired_rows)),
                           pair_check=dict(Counter(r["check"] for r in paired_rows)),
                           training=False, action_release=False)
        plot(rec.path/"figures", source, cfg, paired_rows, summary, states)
    return rec.path


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("source", type=Path)
    print(run(parser.parse_args().source))
