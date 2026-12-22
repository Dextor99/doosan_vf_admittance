"""T25b. Compare two frozen error bounds on the same 55 bending peak differences."""
from itertools import combinations
import json
import os
from math import isfinite

import numpy as np

from . import peak_audit as audit
from .calibrate import wilson
from .identify import checked
from .peak_calibrate import family, CHANNELS, SIGN
from policy.envelope import Bounds
from .peg_dual import save
from .records import ROOT, record_run

CONFIG = ROOT/"configs"/"pair_resolution.json"
METHODS = ("paired", "absolute_sum")


def order(gap, radius, tie):
    """Sign of first minus second, or 0 if the interval intersects the tie band."""
    if not all(map(isfinite, (gap, radius, tie))) or min(radius, tie) < 0:
        raise ValueError("invalid gap, radius or tie band")
    if abs(gap) <= radius + tie:
        return 0
    return 1 if gap > 0 else -1


def screening(rows, candidates, params, limits):
    """Descriptive T24a comparison. Does not change the registered pair menu."""
    extra = np.array([params[k]["radius"] for k in CHANNELS])
    return {k: (bool(np.all(rows[k]["upper"]+extra <= limits)),
                bool(np.all(rows[k]["peak"] <= limits))) for k in candidates}


def pairs(rows, candidates, params, tie):
    if (len(candidates) != 11 or len(set(candidates.values())) != 11
            or not candidates.keys() <= rows.keys()):
        raise ValueError("expected eleven distinct candidates")
    radii = dict(paired=params["paired_nm"]["radius"],
                 absolute_sum=2*params["absolute_nm"]["radius"])
    for a, b in combinations(sorted(candidates), 2):
        pred = rows[a]["bending_pred_nm"]-rows[b]["bending_pred_nm"]
        actual = float(rows[a]["peak"][:, 5].max()-rows[b]["peak"][:, 5].max())
        truth = order(actual, 0., tie)
        error = abs(rows[a]["bending_error"]-rows[b]["bending_error"])
        if not np.isclose(error, abs(actual-pred), atol=1e-16, rtol=1e-13):
            raise ValueError("inconsistent pair error")
        result = dict(a=a, b=b, candidate_a=candidates[a], candidate_b=candidates[b],
                      supported={a, b} == {"+z", "-z"}, predicted_nm=pred, actual_nm=actual,
                      error_nm=error, true_sign=truth, predicted_sign=order(pred, 0., tie))
        for method, radius in radii.items():
            sign = order(pred, radius, tie)
            outcome = ("undecided" if sign == 0 else "tie" if truth == 0 else
                       "correct" if truth == sign else "wrong")
            result[method+"_radius_nm"] = radius
            result[method+"_sign"] = sign
            result[method+"_outcome"] = outcome
            result[method+"_covered"] = error <= radius
        yield result


def summarize(part, method):
    outcomes = [r[method+"_outcome"] for r in part]
    n = len(part)
    skipped = outcomes.count("undecided")
    wrong, ties = outcomes.count("wrong"), outcomes.count("tie")
    decided = n-skipped
    screened = [r for r in part if r["both_m1"]]
    return dict(pairs=n, decided=decided, decided_fraction=decided/n, undecided=skipped,
                both_m1=len(screened), m1_decided=sum(r[method+"_sign"] != 0 for r in screened),
                m1_wrong=sum(r[method+"_outcome"] == "wrong" for r in screened),
                undecided_fraction=skipped/n, correct=outcomes.count("correct"), wrong=wrong,
                wrong_rate=wrong/decided if decided else None, decided_ties=ties,
                actual_ties=sum(r["true_sign"] == 0 for r in part),
                predicted_ties=sum(r["predicted_sign"] == 0 for r in part),
                covered_pairs=sum(r[method+"_covered"] for r in part),
                median_actual_gap_nm=float(np.median([abs(r["actual_nm"]) for r in part])),
                median_predicted_gap_nm=float(np.median([abs(r["predicted_nm"]) for r in part])),
                max_error_nm=max(r["error_nm"] for r in part))


def aggregate(records):
    for mode in ("mouth", "inside"):
        rows = [r for r in records if r["mode"] == mode]
        groups = sorted({r["group_id"] for r in rows})
        if len(groups) != 21:
            raise ValueError("expected 21 diagnostic families per mode")
        for subset in ("all55", "supported1"):
            part = [r for r in rows if subset == "all55" or r["supported"]]
            for method in METHODS:
                by_family = []
                for gid in groups:
                    local = [r for r in part if r["group_id"] == gid]
                    if len(local) != (55 if subset == "all55" else 1) or len({
                            (r["a"], r["b"]) for r in local}) != len(local):
                        raise ValueError("missing or duplicate pair")
                    by_family.append(dict(group_id=gid, **summarize(local, method)))
                hits = sum(r["covered_pairs"] == r["pairs"] for r in by_family)
                lo, hi = wilson(hits, len(groups))
                key = dict(mode=mode, subset=subset, method=method, radius_nm=part[0][method+"_radius_nm"])
                yield (dict(key, families=len(groups), covered_families=hits, coverage_lo=lo,
                            coverage_hi=hi, families_decided=sum(r["decided"] > 0 for r in by_family),
                            families_wrong=sum(r["wrong"] > 0 for r in by_family),
                            reversal_trials=0, reversal_rate=None, **summarize(part, method)),
                       [dict(key, **r) for r in by_family])


def plot(path, records, summary):
    os.environ.setdefault("MPLCONFIGDIR", str(ROOT/".tmp"/"matplotlib"))
    from matplotlib import font_manager
    from matplotlib.figure import Figure
    from matplotlib import rc_context
    font = next(f.name for f in font_manager.fontManager.ttflist if f.name.startswith("Noto Sans CJK"))
    with rc_context({"font.family": font, "axes.unicode_minus": False}):
        fig = Figure(figsize=(11, 5.6), layout="constrained")
        panels = fig.subplots(1, 2)
        for ax, mode, title in zip(panels, ("mouth", "inside"), ("孔口", "孔内")):
            part = [r for r in records if r["mode"] == mode]
            bounds = [r for r in summary if r["mode"] == mode and r["subset"] == "all55"]
            ax.scatter([abs(r["predicted_nm"])*1e6 for r in part],
                       [r["error_nm"]*1e6 for r in part], s=11, alpha=.34, color="#375478")
            for r, label, color in zip(bounds, ("配对差界", "绝对界之和"), ("#008475", "#c35a21")):
                t = 1e6*r["radius_nm"]
                ax.axhline(t, color=color, lw=1.7, label=f"{label}  {t:.1f}")
                ax.axvline(t, color=color, lw=1.5, ls="--")
            wrong = [r for r in part if r["paired_outcome"] == "wrong"]
            if wrong:
                ax.scatter([abs(r["predicted_nm"])*1e6 for r in wrong],
                           [r["error_nm"]*1e6 for r in wrong], marker="x", color="#b52642",
                           s=65, label="配对差界错序", zorder=4)
            ax.set(xlim=(0, None), ylim=(0, None), title=title+"   ·   21 个家族",
                   xlabel="预测弯矩差绝对值 (µN·m)", ylabel="差值预测误差 (µN·m)")
            ax.legend(loc="best", framealpha=.94)
            ax.spines[["top", "right"]].set_visible(False)
        fig.suptitle("弯矩峰值差校准    /    横线以下含边界为覆盖，竖虚线右侧才判断方向", fontsize=15)
        fig.savefig(path, dpi=145)


def run():
    with record_run("pair_resolution", CONFIG) as rec:
        cfg = rec.parameters
        data = ROOT/"outputs"/"peak_diagnostic"/cfg["diagnostic_run"]
        checked(data/"manifest.json", cfg["diagnostic_manifest_sha256"])
        protocol = json.loads(audit.CONFIG.read_bytes())
        if cfg["action_release"] is not False or protocol["pair_target"] != "max_bending_nm_over_100ms":
            raise ValueError("unregistered comparison")
        selected, split, model, radii, base, meta, cal = audit.diagnostic_inputs(data, protocol)
        records = []
        for job in selected:
            for gid, mode, rows in family(job, model, radii, base, meta):
                checks = screening(rows, split["candidates"], cal["params"][mode],
                                   SIGN*np.array(Bounds(**base["example_limits"])))
                for row in pairs(rows, split["candidates"], cal["params"][mode], protocol["pair_tie_nm"]):
                    a, b = checks[row["a"]], checks[row["b"]]
                    row.update(both_m1=a[0] and b[0], both_actual_ok=a[1] and b[1])
                    records.append(dict(group_id=gid, episode_id=job[1]["episode_id"], mode=mode, **row))
        if len(records) != 42*55 or len({r["group_id"] for r in records}) != 42:
            raise ValueError("expected 42 disjoint single-mode families")
        summary, families = [], []
        for result, part in aggregate(records):
            summary.append(result)
            families.extend(part)
        save(rec.path/"pair_resolution.csv", records)
        save(rec.path/"by_mode.csv", summary)
        save(rec.path/"by_family.csv", families)
        plot(rec.path/"figures"/"calibration.png", records, summary)
        rec.summary.update(families=len(selected), candidates=len(split["candidates"]), pairs=len(records),
                           diagnostic=data.name, calibration_sha256=audit.FROZEN,
                           tie_nm=protocol["pair_tie_nm"], reversal_trials=0,
                           reversal_rate=None, action_release=False)
    return rec.path


if __name__ == "__main__":
    print(run())
