"""Fresh three-task engineering forks. No archive sampling or model training."""
from concurrent.futures import ProcessPoolExecutor
from itertools import product
from hashlib import sha256
import json
import numpy as np
import mujoco as mj
from contact_sim import yaw_release as yr
from contact_sim.surface import SurfaceRun
from contact_sim.biaxial import model_for
from contact_sim.pitch import segment
from contact_sim.admittance import LateralAdmittance,AdmittanceConfig
from tasks.biaxial_geometry import H,R,measure,direction
from policy.envelope import Bounds
from .records import ROOT,record_run,_write_json
from .peg_dual import save
from .surface_review import endpoint
from .free_advance_v53 import loads

CONFIG = ROOT/"configs/route_b_fork.json"
DT = .00025


def config(name):
    return json.loads((ROOT/"configs"/(name+".json")).read_bytes())


def design(cfg):
    for i,(task,level,sign,rep) in enumerate(product("PSI",range(2),(-1,1),range(2))):
        yield dict(task=task,level=level,sign=sign,rep=rep,seed=cfg["seed"]+i,
                   name=f"{task}_{level}_{sign}_{rep}",value=sign*cfg[task][level])


def save_trace(folder,action,raw,k,first,ok,progress,complete,reason,**extra):
    if not np.isfinite(raw).all():
        raise ValueError("nonfinite trace")
    np.savez_compressed(folder/(action+".npz"),trace=raw)
    return dict(action=action,prefix=sha256(raw[:k].tobytes()).hexdigest(),fork=k,first_end=min(k+first,len(raw)-1),
                first_ok=bool(ok),p1=float(progress),completed=bool(complete),reason=reason,
                time_s=(len(raw)-1)*DT,**extra)


def surface(c,folder,ep):
    cfg = config("surface")
    run = SurfaceRun(cfg,dict(seed=c["seed"],slope_rad=0.,radius_m=.15-.01*c["rep"],
                             offset_m=0.,bias_rad=0.,friction=.02))
    run.data.xfrc_applied[run.model.body("head").id,2] = c["value"]
    common = (.048,.30,0.)
    run.advance(80,common)
    snap = run.snapshot()
    view = run.view()
    rows = []
    for action,target in (("ease",.24),("maintain",.30),("press",.36)):
        r = SurfaceRun.restore(snap)
        r.advance(240,(.048,target,0.))
        early = endpoint(r,ep)
        r.advance(681,common)
        end = endpoint(r,ep)
        rows.append(save_trace(folder,action,np.asarray(r.trace),80,240,not early["failure"],
            early["ph"],end["completed"],end["failure"] or ("" if end["completed"] else "coverage"),
            coverage=end["ph"],loss=end["loss_fraction"],rmse=end["rmse_n"],arc=end["final_arc_m"]))
    return view,rows


def slot(c,folder,ep):
    cfg = config("placement")
    m = yr.model(cfg,.15+.05*c["rep"])
    d = mj.MjData(m)
    start = np.array([0.,0.,.00025,c["value"]])
    d.qpos[:] = start
    prefix = [yr.drive(m,d,cfg,start) for _ in range(80)]
    state = yr.snapshot(m,d)
    rng = np.random.default_rng(c["seed"])
    sample = np.asarray(prefix)
    view = dict(yaw=float(sample[-16,3]+rng.normal(0,.0005)),
                wrench=(sample[16::8,12:18]+rng.normal(0,[.001]*3+[1e-6]*3,(8,6))).tolist(),
                sample_steps=list(range(16,80,8)),vision_step=64)
    rows = []
    for action,change in (("minus",-.03),("maintain",0.),("plus",.03)):
        d = yr.restore(m,state)
        raw = prefix.copy()
        move = start.copy()
        move[3] += change
        seat = move.copy()
        seat[2] = -.003
        for a,b,count in ((start,move,400),(move,seat,1400),(seat,seat,600)):
            for target in np.linspace(a,b,count+1)[1:]:
                raw.append(yr.drive(m,d,cfg,target))
        for _ in range(481):
            raw.append(yr.drive(m,d,cfg,seat,True))
        raw = np.asarray(raw)
        held,end,bad = yr.evaluate(raw,cfg,ep)
        rows.append(save_trace(folder,action,raw,80,400,not bad[:480].any(),0.,end["completed"],
                    end["failure"] or ("" if end["completed"] else "not_seated"),
                    held=held["constrained"],slip=end["slip_m"],yaw=end["final_yaw_error_rad"],
                    release_s=end["release_hold_s"],final_position=end["final_position_error_m"]))
    return view,rows


def peg(c,folder,ep,*,trigger="force",feedback=False,actions=None):
    cfg = config("path_v53")
    m,f,_ = model_for(dict(cfg,friction=.30+.05*c["rep"]))
    limits = Bounds(**config("envelope_v1")["example_limits"])
    d = mj.MjData(m)
    ref = np.array([c["value"],0.,H+.00545,0.,0.])
    d.qpos[:] = d.ctrl[:] = ref
    prefix = []
    while len(prefix)<120:
        ref[2] -= .00002
        prefix.append(segment(m,d,ref[None],updates=1)[:-1])
        if len(prefix)>=3:
            sample = prefix[-2][0]
            depth = .005-sample[2]+H*direction(sample[3:5])[2]
            if (trigger=="force" and np.linalg.norm(sample[15:18])>=.003) or (trigger=="depth" and depth>=.00055):
                break
    else:
        raise ValueError("no trigger")
    state = yr.snapshot(m,d)
    k = len(prefix)*80
    history = np.vstack(prefix)
    idx = np.arange(k-216,k-159,8)
    q = history[k-160,:5]
    view = dict(xy=(q[:2]-H*direction(q[3:])[:2]).tolist(),vision_step=k-160,
                wrench=history[idx,15:21].tolist(),sample_steps=idx.tolist())
    rows = []
    for action in actions or ("minus","maintain","plus","unload","admittance"):
        d = yr.restore(m,state)
        ctrl = ref.copy()
        chunks = prefix.copy()
        ctl = LateralAdmittance(AdmittanceConfig(.02,(.25,)*2,(6.,)*2,(0.,)*2,(.001,)*2,(.001,)*2))
        stop = "timeout"
        held = 0
        for i in range(400-len(prefix)):
            if action=="admittance" or (feedback and i>=8):
                if i==8 and feedback:
                    anchor = ctrl[:2].copy()
                offset = ctl.step(chunks[-2][0,15:18]).offset_task_m
                ctrl[:2] = (anchor if feedback and i>=8 else ref[:2])+offset[:2]
            if i<8 and action not in ("admittance","advance"):
                ctrl[0] += {"minus":-.00002,"plus":.00002}.get(action,0.)
                if action=="unload":
                    ctrl[2] += .00002
            else:
                ctrl[2] = max(H+.005-cfg["goal_m"],ctrl[2]-.00002)
            block = segment(m,d,ctrl[None],updates=1)
            chunks.append(block[:-1])
            if min(loads(block[:,15:21]*[1,-1,-1,1,-1,-1]).margins(limits).values())<0:
                stop = "load"
                break
            n = direction(block[:,3:5])
            z = .005-block[:,2]+H*n[:,2]
            hit = (z>=.005)&(z-f.axial_m-R*np.linalg.norm(n[:,:2],axis=1)>=cfg["engage_m"])
            held = held+80 if hit.all() else 79-np.flatnonzero(~hit)[-1]
            if held>=400:
                stop = ""
                break
        raw = np.vstack([*chunks,block[-1]])
        depth,valid,_,_ = measure(raw[:,:5],raw[:,-1],f,ep)
        w = raw[:,15:21]*[1,-1,-1,1,-1,-1]
        first = k+640
        ok = len(raw)>first and valid[:first+1].all() and min(loads(w[:first+1]).margins(limits).values())>=0
        if not valid.all():
            stop = "geometry"
        if min(loads(w).margins(limits).values())<0:
            stop = "load"
        rows.append(save_trace(folder,action,raw,k,640,ok,max(depth[:first+1])/.005,not stop,stop,
                    depth=depth[-1],impulse=np.linalg.norm(w[:-1,:2],axis=1).sum()*DT,**loads(w)._asdict()))
    return view,rows


def worker(args):
    c,root = args
    dest = root/c["name"]
    dest.mkdir()
    func,key = {"P":(peg,"peg"),"I":(slot,"placement"),"S":(surface,"surface")}[c["task"]]
    view,rows = func(c,dest,config("endpoints")[key])
    if len({r["prefix"] for r in rows})!=1:
        raise ValueError("prefix mismatch")
    _write_json(dest/"visible.json",view)
    return [dict(**c,**r) for r in rows]


def run():
    with record_run("route_b_fork",CONFIG) as rec:
        jobs = list(design(rec.parameters))
        _write_json(rec.path/"design.json",jobs)
        (rec.path/"protocol.md").write_bytes((ROOT/"docs/reviews/20261223_route_b_fork_protocol.md").read_bytes())
        for name in ("path_v53","placement","surface","endpoints","envelope_v1"):
            _write_json(rec.path/(name+".json"),config(name))
        rows = []
        with ProcessPoolExecutor(6) as pool:
            for batch in pool.map(worker,[(j,rec.path) for j in jobs]):
                rows.extend(batch)
                save(rec.path/"branches.csv",rows)
        rec.summary.update(starts=len(rows),completed=sum(r["completed"] for r in rows))
    print(rec.path)


if __name__=="__main__":
    run()
