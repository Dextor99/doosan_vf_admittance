"""Explain the recorded T40 continuation's empty screens. No action execution."""
import csv
import json
import sys
from math import isclose

import numpy as np

from policy.envelope import Bounds, Envelope, Uncertainty, peg_predictions
from . import branch, episode
from .horizon_review import SOURCE


def explain(view, context):
    model = context[-1]
    limits = Bounds(**model.base["example_limits"])
    v = view["vision"]["values"][-1]
    simple = Uncertainty(v["axis"],(0.,)*3,0.,0.)
    full = Uncertainty(v["axis"],v["half_width_m"],model.base["fixed_angle_rad"],v["half_angle_rad"])
    screen = episode.screen("peg","B2",view,context,0).peg_result
    if screen.allowed:
        raise ValueError("expected empty screen")
    for check in screen.checks:
        if check.action.action_id not in ("advance_1_zero","retreat"):
            continue
        pred = list(peg_predictions(model.model,model.radii,screen.modes,view,check.action.delta[:3]))
        nominal = Envelope(pred,screen.modes,simple,limits).check(1.).rows
        expanded = Envelope(pred,screen.modes,full,limits).check(1.).rows
        parts = []
        for p,a,b in zip(pred,nominal,expanded,strict=True):
            base = a.bounds.resistance_max_n
            peak = model.peak[b.mode]["resistance_max_n"]["radius"]
            parts.append(dict(action=check.action.action_id,mode=b.mode,ms=b.ms,
                              nominal_n=base-p.force_radius_n,residual_n=p.force_radius_n,
                              geometry_n=b.bounds.resistance_max_n-base,peak_n=peak,
                              limit_n=limits.resistance_max_n,
                              excess_n=b.bounds.resistance_max_n+peak-limits.resistance_max_n))
        worst = max(parts,key=lambda r:r["excess_n"])
        if not isclose(worst["excess_n"],-check.margins[1],abs_tol=1e-12):
            raise ValueError("resistance reconstruction mismatch")
        worst["without_geometry_n"] = max(r["excess_n"]-r["geometry_n"] for r in parts)
        worst["without_peak_n"] = max(r["excess_n"]-r["peak_n"] for r in parts)
        worst.update(modes="|".join(screen.modes), inside_from_m=.001-model.mode_limits["depth_band_m"],
                     visible_z_m=v["tip_m"][2],half_width_z_m=v["half_width_m"][2])
        yield worst


def main():
    context = next(episode.cases(json.loads((SOURCE/"config.json").read_bytes()))).context
    rows = []
    with (SOURCE/"episodes.csv").open() as stream:
        for e in csv.DictReader(stream):
            if e["exit"]=="empty":
                view = json.loads((SOURCE/(e["group"]+".json")).read_bytes())[-1]
                trace = np.load(SOURCE/(e["group"]+".npy"))
                age = view["vision"]["age_s"]
                step = int(trace[-1,0])-round(age/branch.DT)
                sample = trace[trace[:,0]==step]
                if len(sample)==0 or not isclose((trace[-1,0]-step)*branch.DT,age):
                    raise ValueError("vision sample not aligned")
                rows.extend(dict(group=e["group"],age_s=age,sampled_depth_m=sample[-1,2],
                                 final_depth_m=trace[-1,2],**r) for r in explain(view,context))
    if len(rows)!=30 or any(r["excess_n"]<=0 for r in rows):
        raise ValueError("unexpected empty-screen cohort")
    writer = csv.DictWriter(sys.stdout,fieldnames=list(rows[0]))
    writer.writeheader()
    writer.writerows(rows)


if __name__=="__main__":
    main()
