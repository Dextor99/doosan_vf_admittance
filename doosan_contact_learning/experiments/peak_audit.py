"""T24a. Paired family coverage and diagnostic screening with frozen peak margins."""
import argparse
import json
from pathlib import Path

import numpy as np

from policy.envelope import Bounds
from .calibrate import wilson
from .peak_calibrate import CHANNELS, SIGN, TIMES, family
from .peak_data import CONFIG, inputs, jobs, read
from .peak_diagnostic import FROZEN, verify
from .peg_dual import save
from .records import _sha256, record_run

SUBSETS = ("all16", "basic7", "menu11", "supported2")
STRATA = ("full", "early", "late", "axial", "switch", "no_switch")


def subsets(split):
    names = set(split["actions"])
    menu = set(split["candidates"])
    basic = {"zero", "+x", "-x", "+y", "-y", "+z", "-z"}
    return dict(all16=names, basic7=basic, menu11=menu, supported2=basic & menu)


def segment_mask(name, action, switches):
    if name == "switch":
        return switches
    if name == "no_switch":
        return ~switches
    if name == "early":
        return np.array(TIMES) <= 40
    if name == "late":
        return np.array(TIMES) > 40
    if name == "axial":
        return np.full(5, action in ("+z", "-z", "advance_2_zero"))
    if name != "full":
        raise ValueError("unknown stratum")
    return np.ones(5, bool)


def screen(part):
    accepted = [x for x in part if x["passed"]]
    actual = [x for x in part if x["actual_ok"]]
    both = [x for x in actual if x["passed"]]
    loss = None
    if both:
        loss = max(x["depth_delta_m"] for x in actual)-max(x["depth_delta_m"] for x in both)
    return dict(actions=len(part), passed=len(accepted), actual_ok=len(actual),
                false_pass=len(accepted)-len(both), false_reject=len(actual)-len(both),
                depth_loss_m=loss, lost_all=int(bool(actual) and not both))


def evaluate(gid, mode, rows, cal, limits, menus, segments, decisions, screens, maxima):
    extras = np.array([cal[k]["radius"] for k in CHANNELS])
    for method, margin in (("M0", np.zeros(6)), ("M1", extras)):
        branch, excess = {}, {}
        for action, r in rows.items():
            bound = r["upper"] + margin
            excess[action] = np.maximum(0., r["peak"]-bound)
            info = dict(group_id=gid, mode=mode, method=method, action=action)
            item = dict(info, passed=bool(np.all(bound <= limits)),
                        actual_ok=bool(np.all(r["peak"] <= limits)),
                        depth_delta_m=r["depth"]-rows["zero"]["depth"], action_release=False)
            decisions.append(item)
            branch[action] = item
            for i, ms in enumerate(TIMES):
                for j, channel in enumerate(CHANNELS):
                    segments.append(dict(info, ms=ms, switch=int(r["switches"][i]), channel=channel,
                                         unit="N" if j < 3 else "N·m", actual=r["peak"][i,j],
                                         peak_ms=r["time"][i,j], m0=r["upper"][i,j],
                                         extra=margin[j], upper=bound[i,j], limit=limits[j],
                                         excess=excess[action][i,j]))
        for subset, names in menus.items():
            key = (mode, method, subset)
            screens.append(dict(group_id=gid, mode=mode, method=method, subset=subset,
                                **screen([branch[a] for a in names])))
            for stratum in STRATA:
                parts = [excess[a][segment_mask(stratum, a, rows[a]["switches"])] for a in names]
                values = np.vstack(parts)
                if len(values):
                    maxima.setdefault((*key, stratum), []).append(values.max(axis=0))


def coverage_table(maxima):
    for (mode, method, subset, stratum), rows in maxima.items():
        data = np.asarray(rows)
        for i, channel in enumerate((*CHANNELS, "joint")):
            joint = channel == "joint"
            passed = np.all(data == 0, axis=1) if joint else data[:, i] == 0
            count = int(passed.sum())
            lo, hi = wilson(count, len(data))
            yield dict(mode=mode, method=method, subset=subset, stratum=stratum,
                       channel=channel, hits=count, families=len(data), coverage=count/len(data),
                       lo=lo, hi=hi, worst=None if joint else data[:, i].max(),
                       unit="" if joint else ("N" if i < 3 else "N·m"))


def screen_table(screens, methods=("M0", "M1")):
    for mode in ("mouth", "inside"):
        for method in methods:
            for subset in SUBSETS:
                part = [r for r in screens if (r["mode"], r["method"], r["subset"]) == (mode, method, subset)]
                if len(part) != 21 or len({r["group_id"] for r in part}) != 21:
                    raise ValueError("incomplete mode")
                totals = {k: sum(r[k] for r in part) for k in
                          ("actions", "passed", "actual_ok", "false_pass", "false_reject", "lost_all")}
                losses = [r["depth_loss_m"] for r in part if r["depth_loss_m"] is not None]
                yield dict(mode=mode, method=method, subset=subset, families=len(part), **totals,
                           empty=sum(r["passed"] == 0 for r in part),
                           single=sum(r["passed"] == 1 for r in part),
                           multiple=sum(r["passed"] > 1 for r in part),
                           comparable=len(losses), mean_depth_loss_m=float(np.mean(losses)) if losses else None)


def diagnostic_inputs(data, cfg):
    """Verify frozen calibration, menu, family roles and diagnostic provenance."""
    plan, split, settings, model, radii, base = inputs(cfg)
    meta = json.loads((data/"manifest.json").read_bytes())
    if (meta["stage"] != "peak_diagnostic" or meta["status"] != "completed"
            or meta["parameters"] != cfg or read(data, meta, "split.json") != split
            or read(data, meta, "summary.json")["role"] != "diagnostic"
            or _sha256(data/"calibration.json") != FROZEN):
        raise ValueError("wrong diagnostic archive")
    cal = read(data, meta, "calibration.json")
    if cal["split_sha256"] != _sha256(data/"split.json"):
        raise ValueError("calibration split changed")
    selected = jobs(plan, split, settings, data, "diagnostic")
    verify(cal, selected, cfg)
    return selected, split, model, radii, base, meta, cal


def run(data):
    with record_run("peak_audit", CONFIG) as rec:
        cfg = rec.parameters
        selected, split, model, radii, base, meta, cal = diagnostic_inputs(data, cfg)
        limits = SIGN*np.array(Bounds(**base["example_limits"]))
        segments, decisions, screens, maxima = [], [], [], {}
        for job in selected:
            for gid, mode, rows in family(job, model, radii, base, meta):
                evaluate(gid, mode, rows, cal["params"][mode], limits, subsets(split),
                         segments, decisions, screens, maxima)
        coverage = list(coverage_table(maxima))
        summary = list(screen_table(screens))
        for name, rows in (("peak_coverage", coverage), ("screen", summary),
                           ("family_screen", screens), ("decisions", decisions), ("peaks", segments)):
            save(rec.path/(name+".csv"), rows)
        rec.summary.update(diagnostic=data.name, diagnostic_manifest_sha256=_sha256(data/"manifest.json"),
                           calibration_sha256=FROZEN, families=len(selected), branches=len(decisions)//2,
                           joint_all16=[r for r in coverage if r["channel"] == "joint"
                                        and r["stratum"] == "full" and r["subset"] == "all16"],
                           action_release=False)
    return rec.path


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("data", type=Path)
    print(run(parser.parse_args().data))
