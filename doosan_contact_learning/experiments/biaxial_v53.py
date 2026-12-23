"""V5.3 D1 known-angle development. No training or hardware interface."""
from concurrent.futures import ProcessPoolExecutor
from time import perf_counter_ns
import json

import mujoco as mj
import numpy as np

from contact_sim.biaxial import model_for
from contact_sim.pitch import segment
from contact_sim.pitch import PitchCheckpoint
from tasks.pitch_geometry import H,score
from tasks.biaxial_geometry import direction,measure
from .biaxial_plan import CONFIG,PROTOCOL,settings,design
from .check_v53 import verify
from policy.envelope import Bounds
from .free_advance_v53 import loads
from .identify import checked
from .records import ROOT,record_run,_write_json
from .peg_dual import save

PLAN = ROOT/"outputs/biaxial_plan/20261223T030237_278980Z_01ee95708e15"
DIGEST = "e268e1bdc0d1be913236c65e81719f2deba8fcfee8787f9ae286ae2654dbc100"


def commands(ref,observed,initial,active,remaining,index,insert):
    if not np.isfinite([*ref,*observed,*initial,remaining]).all() or remaining<0:
        raise ValueError("invalid observation or budget")
    target = ref.copy()
    radius = np.linalg.norm(observed[:2])
    if index<4:
        phase = "orient"
        if active:
            target[3:] = initial*(3-index)/4
    elif not insert and remaining>1e-14 and radius>.00025:
        phase = "center"
        step = min(remaining,.0001)
        target[:2] -= observed[:2]*step/radius
        remaining -= step
    else:
        insert = True
        target[2] = max(-.0001,ref[2]-.0001)
        phase = "hold" if abs(target[2]-ref[2])<1e-12 else "insert"
    if not active and not np.array_equal(target[3:],initial):
        raise ValueError("held reference changed")
    ctrl = np.linspace(ref,target,6)[1:]
    ctrl[:,:3] += H*direction(ctrl[:,3:])
    return ctrl,target,insert,phase,remaining


def rollout(model,fixture,job,active,root,cfg,endpoint,limits):
    idx = job["group"]
    budget = remaining = job["budget_mm"]*.001
    dt = model.opt.timestep
    initial = np.radians([job["rx_deg"],job["ry_deg"]])
    ref = np.r_[job["x_mm"]*.001,job["y_mm"]*.001,.00545,initial]
    data = mj.MjData(model)
    data.qpos[:3] = ref[:3]+H*direction(initial)
    data.qpos[3:] = initial
    data.ctrl[:] = data.qpos
    lag = round(.04/dt)
    history = np.tile(data.qpos,(lag+1,1))
    insert = False
    trace,events,depths,valids,gaps = [],[],[],[],[]
    eid = f'd{idx:02d}_'+("active" if active else "lock")
    replays = 0
    for i in range(cfg["segments"]):
        checkpoint = None
        if i in (2,52):
            checkpoint = PitchCheckpoint.capture(model,data,history,ref,insert,i,remaining)
        start = perf_counter_ns()
        obs = history[0,:3]-H*direction(history[0,3:])
        ctrl,target,next_insert,phase,left = commands(ref,obs,initial,active,remaining,i,insert)
        ms = (perf_counter_ns()-start)*1e-6
        if ms>=cfg["budget_ms"]:
            events.append(dict(episode=eid,index=i,phase=phase,compute_ms=ms,executed=False))
            stop = "decision_timeout"
            break
        rows = segment(model,data,ctrl)
        if checkpoint is not None:
            clone,queue,prior,mode,index = checkpoint.restore(model)
            tip = queue[0,:3]-H*direction(queue[0,3:])
            repeat = commands(prior,tip,initial,active,checkpoint.remaining,index,mode)[0]
            np.testing.assert_array_equal(repeat,ctrl)
            np.testing.assert_array_equal(segment(model,clone,repeat),rows)
            replays += 1
        if data.warning.number.any() or abs(data.time-(i+1)*.1)>1e-10:
            raise ValueError("bad integration")
        history = rows[-lag-1:,:5].copy()
        ref,insert,remaining = target,next_insert,left
        depth,valid,gap,overlap = measure(rows[:,:5],rows[:,-1],fixture,endpoint)
        trace.append(rows[:-1])
        depths.append(depth[:-1])
        valids.append(valid[:-1])
        gaps.append(gap[:-1])
        result = score(np.r_[np.concatenate(depths),depth[-1]],
                       np.r_[np.concatenate(valids),valid[-1]],dt,endpoint)
        # World +Z is resistance, transform the full wrench to the fixed insertion frame.
        w = rows[:,15:21]*[1,-1,-1,1,-1,-1]
        bad = [k for k,v in loads(w).margins(limits).items() if v<0]
        stop = "overload" if bad else result["terminal"]
        events.append(dict(episode=eid,index=i,phase=phase,compute_ms=ms,executed=True,
                           tip_x_m=obs[0],tip_y_m=obs[1],rx_rad=ref[3],ry_rad=ref[4],remaining_m=remaining,depth_m=depth[-1],violations="|".join(bad)))
        if stop:
            break
    else:
        stop = "timeout"
    if not trace:
        initial_row = np.zeros(22)
        initial_row[:5] = data.qpos
        initial_row[10:15] = data.ctrl
        rows = initial_row[None,:]
        depth,valid,gap,overlap = measure(rows[:,:5],rows[:,-1],fixture,endpoint)
        result = score(depth,valid,dt,endpoint)
        trace.append(rows[:0])
        gaps.append(gap[:0])
    raw = np.vstack([*trace,rows[-1]])
    actual = raw[:,3:5]
    tip = raw[:,:3]-H*direction(actual)
    touching = np.linalg.norm(raw[:-1,15:18],axis=1)>0
    gap = np.r_[np.concatenate(gaps),gap[-1]]
    np.savez_compressed(root/(eid+".npz"),trace=raw,gap=gap)
    peak = loads(raw[:,15:21]*[1,-1,-1,1,-1,-1])
    return dict(episode=eid,**job,method="active" if active else "lock",replays=replays,
                exit=stop,qualified=stop=="completed",time_s=(len(raw)-1)*dt,
                contact_s=touching.sum()*dt,first_contact_s=touching.argmax()*dt if touching.any() else None,
                used_mm=(budget-remaining)*1000,overlap_mm=overlap[-1]*1000,
                shift_mm=np.linalg.norm(tip[-1,:2]-tip[0,:2])*1000,
                center_mm=np.linalg.norm(raw[-1,:2]-raw[0,:2])*1000,
                end_rx_deg=np.degrees(actual[-1,0]),end_ry_deg=np.degrees(actual[-1,1]),
                tracking_deg=np.degrees(np.linalg.norm(actual-raw[:,13:15],axis=1).max()),
                max_excess_m=max(0.,float(gap.max())),max_penetration_m=float(raw[:,-1].max()),
                **peak._asdict(),**result),events


def pair(args):
    job,cfg,root,endpoint,limits = args
    model,fixture,_ = model_for(settings(cfg,job),job["variant"])
    return [rollout(model,fixture,job,active,root,cfg,endpoint,limits) for active in (False,True)]


def run():
    with record_run("biaxial_v53",CONFIG) as rec:
        cfg = rec.parameters
        if (any(cfg[k] is not False for k in ("training","formal","action_release"))
                or cfg["segments"]!=80 or cfg["budget_ms"]!=50 or cfg["gap_m"]!=.00045):
            raise ValueError("development only")
        endpoint = json.loads(checked(ROOT/"configs/endpoints.json",cfg["endpoint_sha256"]).read_bytes())["peg"]
        limits = Bounds(**json.loads((ROOT/"configs/envelope_v1.json").read_bytes())["example_limits"])
        checked(PLAN/"manifest.json",DIGEST)
        verify(PLAN,"biaxial_plan")
        plan = json.loads((PLAN/"cases.json").read_bytes())
        if (plan!=design() or (PLAN/"protocol.md").read_bytes()!=PROTOCOL.read_bytes()
                or (PLAN/"config.json").read_bytes()!=CONFIG.read_bytes()):
            raise ValueError("plan changed")
        rec.summary.update(prediction_sha256=DIGEST)
        _write_json(rec.path/"plan.json",plan)
        _write_json(rec.path/"limits.json",limits._asdict())
        (rec.path/"protocol.md").write_bytes(PROTOCOL.read_bytes())
        for job in plan:
            name = f'{job["variant"]}_{job["gap_mm"]}_{job["friction"]}.xml'
            (rec.path/name).write_text(model_for(settings(cfg,job),job["variant"])[2])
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
