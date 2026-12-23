"""V5.3 C known-angle development. No training or hardware interface."""
from concurrent.futures import ProcessPoolExecutor
from itertools import product
from math import radians, degrees
from time import perf_counter_ns
import json

import mujoco as mj
import numpy as np

from contact_sim.pitch import model_for, segment
from contact_sim.pitch import PitchCheckpoint
from tasks.pitch_geometry import H, axis, measure, score
from policy.envelope import Bounds
from .free_advance_v53 import loads
from .identify import checked
from .records import ROOT,record_run,_write_json
from .peg_dual import save

CONFIG = ROOT/"configs/pitch_v53.json"
PROTOCOL = ROOT/"docs/reviews/20261223_V53_C_protocol.md"
VARIANTS = ("base","fine","faces64","seam","fast")


def design():
    for x,angle in product((0.,-.6,.6),(0,-2,2)):
        yield "vision",x,angle,"base"
    for variant in VARIANTS:
        for x,angle in product((-.36,.36),(-2,2)):
            yield "limited",x,angle,variant


def commands(ref,observed,initial,active,kind,index,insert):
    """Rx/Rz disabled. World +Y pitch, reference is [tip X,Y,Z,angle]."""
    if not np.isfinite([*ref,*observed,initial]).all() or kind not in ("limited","vision"):
        raise ValueError("invalid observation")
    target = ref.copy()
    if index<4:
        phase = "orient"
        if active:
            target[3] = initial*(3-index)/4
    elif not insert and kind=="vision" and np.linalg.norm(observed[:2])>.00025:
        phase = "center"
        target[:2] -= observed[:2]*.0001/np.linalg.norm(observed[:2])
    else:
        insert = True
        target[2] = max(-.0001,ref[2]-.0001)
        phase = "hold" if abs(target[2]-ref[2])<1e-12 else "insert"
    if not active and target[3]!=initial:
        raise ValueError("locked pitch reference changed")
    ctrl = np.linspace(ref,target,6)[1:]
    for row in ctrl:
        row[:3] += H*axis(row[3])
    return ctrl,target,insert,phase


def rollout(model,fixture,job,active,root,cfg,endpoint,limits):
    idx,kind,x,angle,variant = job
    dt = model.opt.timestep
    initial = radians(angle)
    ref = np.array([x*.001,0.,.00545,initial])
    data = mj.MjData(model)
    data.qpos[:3] = ref[:3]+H*axis(initial)
    data.qpos[3] = initial
    data.ctrl[:] = data.qpos
    lag = round(.04/dt)
    history = np.tile(data.qpos,(lag+1,1))
    insert = False
    trace,events,depths,valids,gaps = [],[],[],[],[]
    eid = f'c{idx:02d}_'+("active" if active else "lock")
    replays = 0
    for i in range(cfg["segments"]):
        checkpoint = None
        if i in (2,52):
            checkpoint = PitchCheckpoint.capture(model,data,history,ref,insert,i)
        start = perf_counter_ns()
        obs = history[0,:3]-H*axis(history[0,3])
        ctrl,target,next_insert,phase = commands(ref,obs,initial,active,kind,i,insert)
        ms = (perf_counter_ns()-start)*1e-6
        if ms>=cfg["budget_ms"]:
            events.append(dict(episode=eid,index=i,phase=phase,compute_ms=ms,executed=False))
            stop = "decision_timeout"
            break
        rows = segment(model,data,ctrl)
        if checkpoint is not None:
            clone,queue,prior,mode,index = checkpoint.restore(model)
            tip = queue[0,:3]-H*axis(queue[0,3])
            repeat = commands(prior,tip,initial,active,kind,index,mode)[0]
            np.testing.assert_array_equal(repeat,ctrl)
            np.testing.assert_array_equal(segment(model,clone,repeat),rows)
            replays += 1
        if data.warning.number.any() or abs(data.time-(i+1)*.1)>1e-10:
            raise ValueError("bad integration")
        history = rows[-lag-1:,:4].copy()
        ref,insert = target,next_insert
        depth,valid,gap = measure(rows[:,:4],rows[:,18],fixture,endpoint)
        trace.append(rows[:-1])
        depths.append(depth[:-1])
        valids.append(valid[:-1])
        gaps.append(gap[:-1])
        result = score(np.r_[np.concatenate(depths),depth[-1]],
                       np.r_[np.concatenate(valids),valid[-1]],dt,endpoint)
        # World +Z is resistance, transform the full wrench to the fixed insertion frame.
        w = rows[:,12:18]*[1,-1,-1,1,-1,-1]
        bad = [k for k,v in loads(w).margins(limits).items() if v<0]
        stop = "overload" if bad else result["terminal"]
        events.append(dict(episode=eid,index=i,phase=phase,compute_ms=ms,executed=True,
                           tip_x_m=obs[0],angle_rad=ref[3],depth_m=depth[-1],violations="|".join(bad)))
        if stop:
            break
    else:
        stop = "timeout"
    if not trace:
        initial_row = np.zeros(19)
        initial_row[:4] = data.qpos
        initial_row[8:12] = data.ctrl
        rows = initial_row[None,:]
        depth,valid,gap = measure(rows[:,:4],rows[:,18],fixture,endpoint)
        result = score(depth,valid,dt,endpoint)
        trace.append(rows[:0])
        gaps.append(gap[:0])
    raw = np.vstack([*trace,rows[-1]])
    actual = raw[:,3]
    error = actual-raw[:,11]
    gap = np.r_[np.concatenate(gaps),gap[-1]]
    np.savez_compressed(root/(eid+".npz"),trace=raw,gap=gap)
    peak = loads(raw[:,12:18]*[1,-1,-1,1,-1,-1])
    return dict(episode=eid,group=idx,kind=kind,x_mm=x,angle_deg=angle,variant=variant,
                method="active" if active else "lock",replays=replays,exit=stop,qualified=stop=="completed",
                time_s=(len(raw)-1)*dt,contact_s=np.count_nonzero(np.linalg.norm(raw[:-1,12:15],axis=1)>0)*dt,
                end_deg=degrees(actual[-1]),tracking_deg=degrees(max(abs(error))),
                max_excess_m=max(0.,float(gap.max())),max_penetration_m=float(raw[:,18].max()),
                **peak._asdict(),**result),events


def pair(args):
    job,cfg,root,endpoint,limits = args
    model,fixture,_ = model_for(cfg,job[-1])
    return [rollout(model,fixture,job,active,root,cfg,endpoint,limits) for active in (False,True)]


def run():
    with record_run("pitch_v53",CONFIG) as rec:
        cfg = rec.parameters
        if (any(cfg[k] is not False for k in ("training","formal","action_release"))
                or cfg["segments"]!=80 or cfg["budget_ms"]!=50 or cfg["gap_m"]!=.00045):
            raise ValueError("development only")
        endpoint = json.loads(checked(ROOT/"configs/endpoints.json",cfg["endpoint_sha256"]).read_bytes())["peg"]
        limits = Bounds(**json.loads((ROOT/"configs/envelope_v1.json").read_bytes())["example_limits"])
        plan = [(i,*v) for i,v in enumerate(design())]
        _write_json(rec.path/"plan.json",plan)
        _write_json(rec.path/"limits.json",limits._asdict())
        (rec.path/"protocol.md").write_bytes(PROTOCOL.read_bytes())
        for variant in VARIANTS:
            (rec.path/(variant+".xml")).write_text(model_for(cfg,variant)[2])
        eps,ds = [],[]
        with ProcessPoolExecutor(max_workers=5) as pool:
            for results in pool.map(pair,[(job,cfg,rec.path,endpoint,limits) for job in plan]):
                for ep,rows in results:
                    eps.append(ep)
                    ds.extend(rows)
                save(rec.path/"episodes.csv",eps)
                save(rec.path/"decisions.csv",ds)
        rec.summary.update(starts=len(eps),qualified=sum(e["qualified"] for e in eps),decisions=len(ds),
                           training=False,formal=False,action_release=False)
    return rec.path


if __name__=="__main__":
    print(run())
