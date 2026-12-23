"""V5.3 A1 vertical free-space simulation only. No robot or contact recovery."""
from concurrent.futures import ProcessPoolExecutor
from copy import deepcopy
import json
from time import perf_counter_ns

import numpy as np

from tasks.interfaces import Candidate
from policy.envelope import Bounds
from policy.load_model import features
from . import episode, physical_pilot, branch, peg_horizon
from .peg_dual import save
from .peg_pilot import PEG_HALF_LENGTH_M, PLATE_HALF_THICKNESS_M
from .records import ROOT, record_run, _write_json

CONFIG = ROOT/"configs/free_advance_v53.json"
STEP = .0001
GAP = .00045


def free_choice(view, context):
    """Valid only for the registered fixed-axis, no-contact fixture."""
    if view is None:
        return None,"invalid_observation"
    try:
        signal = features(view,(0.,)*3,"force")
        v = view["vision"]["values"][-1]
        p = view["pose"]["values"][-1]
        width = np.asarray(v["half_width_m"],float)
        last = np.asarray(p["previous_cmd_m"],float)
        center = np.asarray(p["center_m"],float)
        if (any(a.shape!=(3,) or not np.isfinite(a).all() for a in (width,last,center))
                or min(width)<0):
            return None,"invalid_observation"
    except (ValueError,TypeError,KeyError,IndexError):
        return None,"invalid_observation"
    if np.linalg.norm(signal[3:6])>=context[-1].mode_limits["contact_n"]:
        return None,"contact_or_load"
    if np.linalg.norm(abs(signal[:2])+width[:2])+.000025>=GAP:
        return None,"uncertain_clearance"
    if max(abs(center-last))>STEP:
        return None,"tracking"
    depth = last[2]+PEG_HALF_LENGTH_M
    if depth<0 or depth>.0051+1e-12:
        return None,"command_range"
    dz = min(STEP,max(0.,.0051-depth))
    if dz<1e-12:
        dz = 0.
    if np.any(abs(last+[0.,0.,dz])>context[1]["peg"]["reference_box_m"]):
        return None,"command_range"
    return Candidate("free_z" if dz else "hold",(0.,0.,dz,0.,0.,0.)),""


def loads(w):
    f,m = w[:,:3],w[:,3:]
    return Bounds(float((-f[:,2]).min()),float((-f[:,2]).max()),
                  float(np.linalg.norm(f[:,:2],axis=1).max()),float(m[:,2].min()),
                  float(m[:,2].max()),float(np.linalg.norm(m[:,:2],axis=1).max()))


def play(case,method,root,cfg):
    env = episode.Peg(case)
    name = case.group+"_"+method
    limits = Bounds(**case.context[-1].base["example_limits"])
    pre = loads(env.prefix[:,8:])
    failure = "prefix_overload" if min(pre.margins(limits).values())<0 else ""
    result = env.outcome()
    flags = episode.terminal(result,failure)
    rows,views = [],[]
    for i in range(cfg["segments"]):
        if flags:
            break
        start = perf_counter_ns()
        view = env.view()
        if method=="B2":
            menu = episode.screen("peg","B2",view,case.context,i)
            key = menu.choose(view,case.context,"B2")
            cmd = menu.commands.get(key)
            reason = "invalid_observation" if view is None else "empty"
        else:
            cmd,reason = free_choice(view,case.context)
        ms = (perf_counter_ns()-start)*1e-6
        views.append(view)
        expired = ms>=cfg["budget_ms"]
        if expired or cmd is None:
            flags = ["decision_timeout" if expired else reason]
        else:
            env.advance(cmd)
            result = env.outcome()
            flags = episode.terminal(result,env.failure,i+1==cfg["segments"])
        rows.append(dict(episode=name,index=i,step=branch.START+i*branch.STEPS,
                         choice=cmd.action_id if cmd else None,compute_ms=ms,
                         executed=cmd.action_id if cmd and not expired else None,
                         exit=flags[0] if flags else "",depth_m=result["final_depth_m"]))
    trace = env.trace()
    np.save(root/(name+".npy"),trace)
    _write_json(root/(name+".json"),views)
    data = episode.metrics(env)
    np.savez(root/(name+"_steps.npz"),**data)
    w = data["wrench"]
    passed = np.flatnonzero(data["progress"][:,0]*case.endpoint["target_m"]>=case.fixture["chamfer_m"])
    ep = dict(episode=name,group=case.group,method=method,exit=flags[0],flags="|".join(flags),
              qualified=flags[0]=="completed",executed=len(env.traces),
              hold_segments=sum(r["executed"]=="hold" for r in rows),
              first_throat_s=float(passed[0]*branch.DT) if len(passed) else None,
              total_s=env.step*branch.DT,net_m=result["final_depth_m"]+.00045,
              impulse_ns=float(np.linalg.norm(w[:-1,:2],axis=1).sum()*branch.DT),
              **loads(w)._asdict(),**result)
    return ep,rows


def pair(args):
    template,settings,cfg,root,i = args
    seed = cfg["seed"]+i
    x = cfg["offset_mm"][i]/1000
    z = PEG_HALF_LENGTH_M+PLATE_HALF_THICKNESS_M
    fixture = dict(group_id=f"free_dev_{seed}",seed=seed,split_role="development",
                   peg_radius_m=.005,bore_radius_m=.005+GAP,clamp_rad=0.,chamfer_m=.001,
                   friction=.3,initial=[x,0.,z+.00045],target=[x,0.,z-.0003],delta=[0.]*3)
    settings = deepcopy(settings)
    settings["sensors"]["vision"]["occluded_seq"] = list(range(26,31)) if i==3 else []
    case = physical_pilot.prepare(template,fixture,settings,root)
    _write_json(root/case.group/"fixture.json",fixture)
    case.initial = (*case.initial[:3],peg_horizon.continuation(case.context[0],seed))
    return [play(case,m,root,cfg) for m in ("B2","A1")[::(-1)**i]]


def run():
    with record_run("free_advance_v53",CONFIG) as rec:
        cfg = rec.parameters
        if (any(cfg[k] is not False for k in ("formal","training","action_release"))
                or cfg["segments"]!=52 or cfg["budget_ms"]!=50 or cfg["seed"]!=531000
                or cfg["offset_mm"]!=[0,.1,-.1,0]):
            raise ValueError("A1 protocol mismatch")
        template = next(episode.cases(json.loads(episode.CONFIG.read_bytes())))
        jobs,_,_ = branch.inputs(template.context[0])
        (rec.path/"protocol.md").write_bytes((ROOT/"docs/reviews/20261223_V53_A_protocol.md").read_bytes())
        eps,ds = [],[]
        with ProcessPoolExecutor(max_workers=4) as pool:
            for results in pool.map(pair,[(template,jobs[0][0],cfg,rec.path,i) for i in range(4)]):
                for ep,rows in results:
                    eps.append(ep)
                    ds.extend(rows)
                save(rec.path/"episodes.csv",eps)
                save(rec.path/"decisions.csv",ds)
        rec.summary.update(exits={e["episode"]:e["exit"] for e in eps},decisions=len(ds),
                           training=False,action_release=False,formal=False)
    return rec.path


if __name__=="__main__":
    print(run())
