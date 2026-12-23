"""Isolate force refresh and friction at identical starts, XYZ only."""
from concurrent.futures import ProcessPoolExecutor
from itertools import product
import json
import mujoco as mj
import numpy as np
from contact_sim.pitch import model_for,segment
from contact_sim.admittance import AdmittanceConfig,LateralAdmittance
from tasks.pitch_geometry import H,measure,score
from policy.envelope import Bounds
from .free_advance_v53 import loads
from .path_v53 import CFG
from .records import ROOT,record_run,_write_json
from .peg_dual import save

GAINS = ((.5,10,50),(.25,6,10),(.25,6,0))


def trial(job):
    cfg,root,label,period,g,r,gap,axis,mu = job
    model,f,_ = model_for(dict(cfg,friction=mu,gap_m=gap*.001),hinge=False)
    dt = model.opt.timestep
    mass,damp,k = GAINS[g]
    ctl = LateralAdmittance(AdmittanceConfig(.02,(mass,)*2,(damp,)*2,(k,)*2,(.001,)*2,(.001,)*2))
    ep = json.loads((ROOT/"configs/endpoints.json").read_bytes())["peg"]
    limits = Bounds(**json.loads((ROOT/"configs/envelope_v1.json").read_bytes())["example_limits"])
    data = mj.MjData(model)
    xy = np.array(axis)*r*.001
    data.ctrl[:] = data.qpos[:] = np.r_[xy,H+.00545]
    trace = []
    off = np.zeros(2)
    stop = "timeout"
    held = 0
    for j in range(400):
        if j%period==0:
            force = np.zeros(3) if j<3 else trace[j-3][-8:,9:12].mean(axis=0)
            for _ in range(period):
                new = ctl.step(force)
            step = (np.array(new.offset_task_m[:2])-off)/period
        off += step
        cmd = np.r_[xy+off,H+max(-.0001,.00545-.00002*(j+1))]
        rows = segment(model,data,cmd[None],updates=1)
        trace.append(rows[:-1])
        if min(loads(rows[:,9:15]*[1,-1,-1,1,-1,-1]).margins(limits).values())<0:
            stop = "load"
            break
        held = held+1 if (rows[:,2]<=H).all() else 0
        if held>=5:
            stop = "held"
            break
    raw = np.vstack([*trace,rows[-1]])
    depth,valid,_ = measure(np.column_stack((raw[:,:3],np.zeros(len(raw)))),raw[:,-1],f,ep)
    result = score(depth,valid,dt,ep)
    name = f"{label}_{period}_{g}_{r}_{gap}_{axis[0]}_{mu}"
    np.savez_compressed(root/(name+".npz"),trace=raw)
    return dict(id=name,period_ms=period*20,gain=g,radius=r,gap=gap,axis=axis,mu=mu,
                stop=stop,qualified=stop=="held" and result["terminal"]=="completed",
                time_s=(len(raw)-1)*dt,lateral_ns=np.linalg.norm(raw[:-1,9:11],axis=1).sum()*dt,
                **loads(raw[:,9:15]*[1,-1,-1,1,-1,-1])._asdict(),**result)


def run():
    with record_run("refresh_v53",CFG) as rec,ProcessPoolExecutor(5) as pool:
        (rec.path/"protocol.md").write_bytes((ROOT/"docs/reviews/20261223_V53_refresh_protocol.md").read_bytes())
        common = rec.parameters,rec.path
        tune = list(pool.map(trial,[(*common,"fit",p,g,1.18,.5,(.6,.8),mu)
                                    for p,g,mu in product((1,5),range(3),(.3,.7))]))
        save(rec.path/"fit.csv",tune)
        chosen = {}
        for p in (1,5):
            def rank(g):
                passed = [e for e in tune if e["period_ms"]==20*p and e["gain"]==g and e["qualified"]]
                return -len(passed),sum(e["lateral_ns"] for e in passed),sum(e["time_s"] for e in passed),g
            chosen[p] = min(range(3),key=rank)
        _write_json(rec.path/"selected.json",chosen)
        jobs = [(*common,"eval",p,g,*c) for p in (1,5) for g in sorted({0,chosen[p]})
                for c in product((1.06,1.30),(.45,.55),((1,0),(-1,0)),(.3,.7))]
        result = list(pool.map(trial,jobs))
        save(rec.path/"eval.csv",result)
        rec.summary.update(starts=len(result),passed=sum(e["qualified"] for e in result))
    print(rec.path)


if __name__=="__main__":
    run()
