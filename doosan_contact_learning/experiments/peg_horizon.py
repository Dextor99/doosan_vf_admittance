"""Fixed T40 development groups only. Inspect continuation, never certify a policy."""
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
import json
from math import atan2, cos, hypot, pi
from time import perf_counter_ns

import numpy as np

from . import branch, episode, physical_pilot
from .peg_dual import save
from .pilot_report import RUN
from .records import ROOT, record_run, _write_json, _sha256

LIMIT = 52
PROTOCOL = ROOT/"docs/reviews/20261223_horizon_protocol.md"


def throat_gap(x, y, f, endpoint):
    pitch = 2*pi/endpoint["faces"]
    theta = (atan2(y,x)-f["clamp_rad"]+pitch/2) % pitch-pitch/2
    clearance = f["bore_radius_m"]-f["peg_radius_m"]
    return hypot(x,y)*cos(theta)-clearance-endpoint["tolerance_m"]


def continuation(cfg, seed):
    original = branch.disturbance(cfg,seed,0)
    extended = branch.disturbance(dict(cfg,max_segments=LIMIT),seed,0)
    np.testing.assert_array_equal(extended[:len(original)],original)
    return extended


def play(args):
    template, settings, fixture, root = args
    group = fixture["group_id"]
    case = physical_pilot.prepare(template,fixture,settings,root)
    case.initial = (*case.initial[:3],continuation(case.context[0],fixture["seed"]))
    env = episode.Peg(case)
    result = env.outcome()
    flags = episode.terminal(result,env.failure)
    decisions, views = [], []
    old = np.load(RUN/(group+"_B2.npy"))
    if old.shape!=(4*(branch.STEPS+1),len(branch.COLUMNS)):
        raise ValueError("unexpected T40 prefix")
    for i in range(LIMIT):
        if flags:
            break
        start = perf_counter_ns()
        view = env.view()
        menu = episode.screen("peg","B2",view,case.context,i)
        choice = menu.choose(view,case.context,"B2")
        ms = (perf_counter_ns()-start)*1e-6
        views.append(view)
        if ms>=50:
            flags = ["decision_timeout"]
        elif not choice:
            flags = ["invalid_observation" if menu.phase=="missing" else "empty"]
        else:
            env.advance(menu.commands[choice])
            if i<4:
                j = i*(branch.STEPS+1)
                np.testing.assert_array_equal(env.traces[-1][:-1],old[j:j+branch.STEPS])
            result = env.outcome()
            flags = episode.terminal(result,env.failure,i+1==LIMIT)
        decisions.append(dict(group=group,index=i,choice=choice,compute_ms=ms,
                              executed=choice if ms<50 else None,exit=flags[0] if flags else "",
                              rejected=json.dumps(menu.rejected),ph=result["ph"]))
    trace = env.trace()
    np.save(root/(group+".npy"),trace)
    _write_json(root/(group+".json"),views)
    prefix = env.prefix[-1,1:3]
    xy = trace[-1,4:6] if len(trace) else prefix
    return dict(group=group,stratum=fixture["stratum"],segments=len(env.traces),
                matched_segments=min(len(env.traces),4),exit=flags[0],flags="|".join(flags),
                start_gap_m=throat_gap(*prefix,fixture,case.endpoint),
                end_gap_m=throat_gap(*xy,fixture,case.endpoint),
                lateral_shift_m=float(np.linalg.norm(xy-prefix)),**result),decisions


def run():
    with record_run("peg_horizon",episode.CONFIG) as rec:
        if (RUN/"config.json").read_bytes()!=episode.CONFIG.read_bytes():
            raise ValueError("T40 configuration changed")
        template = next(episode.cases(rec.parameters))
        jobs, _, _ = branch.inputs(template.context[0])
        fixtures = [f for t,f in json.loads((RUN/"plan.json").read_bytes()) if t=="peg"]
        if (len(fixtures)!=20 or any(f["seed"]!=401000+i or f["group_id"]!=f"mouth_dev_{401000+i}"
                                     or f["split_role"]!="development" for i,f in enumerate(fixtures))):
            raise ValueError("T40 development groups required")
        (rec.path/"protocol.md").write_bytes(PROTOCOL.read_bytes())
        _write_json(rec.path/"fixtures.json",fixtures)
        rows, decisions = [], []
        with ProcessPoolExecutor(max_workers=4) as pool:
            for row, part in pool.map(play,[(template,jobs[0][0],f,rec.path) for f in fixtures]):
                rows.append(row)
                decisions.extend(part)
                save(rec.path/"episodes.csv",rows)
                save(rec.path/"decisions.csv",decisions)
        rec.summary.update(parent=RUN.name,plan_sha256=_sha256(RUN/"plan.json"),
                           segments_limit=LIMIT,exits=dict(Counter(r["exit"] for r in rows)),
                           decisions=len(decisions),training=False,action_release=False,formal=False)
    return rec.path


if __name__=="__main__":
    print(run())
