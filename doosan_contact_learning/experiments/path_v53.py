"""D2/E synthetic paired experiment. No hardware or training."""
import json
from concurrent.futures import ProcessPoolExecutor
from time import perf_counter_ns
from hashlib import sha256
import numpy as np
import mujoco as mj
from contact_sim.biaxial import model_for
from contact_sim.pitch import segment
from tasks.biaxial_geometry import H,R,direction,measure
from policy.path_v53 import choose,recover,excess
from policy.envelope import Bounds
from .free_advance_v53 import loads
from .records import ROOT,record_run,_write_json
from .peg_dual import save
from .identify import checked

CFG = ROOT/"configs/path_v53.json"
PROTOCOL = ROOT/"docs/reviews/20261223_V53_D2_protocol.md"
A = ("vision","minimum","always","fixed","select")


def design():
    cases = []
    def add(r=.36,axis=(.8,-.6),a=(1.2,1.6),u=None,gap=.45,mu=.3,variant="base"):
        cases.append(dict(case=len(cases),radius=r,axis=axis,angles=a,budget=u,gap=gap,mu=mu,variant=variant))
    add(axis=(-.8,.6))
    add(axis=(.6,.8))
    add(gap=.55)
    add(.60)
    add(u=40)
    add(u=80)
    add(axis=(1,0),u=0)
    add(axis=(1,0),a=(0,2),u=40)
    add(.60,u=0)
    add(.60,u=0,mu=.7)
    add(.50,u=20)
    add(.50,(-.8,.6),(-1.2,-1.6),20)
    for c in cases:
        for clock in ("equal","cycle"):
            yield "A",clock,c,A
        for fault in ("vision_bias","remount","lag"):
            yield "B",fault,c,("select","robust")
    for m in (.3,.7):
        for v in ("base","seam"):
            add(.60,mu=m,variant=v)
            add(.52,(-.8,.6),(-1.2,-1.6),mu=m,variant=v)
            add(.55,(1,0),(0,0),mu=m,variant=v)
    for c in cases[12:]:
        yield "C","cycle",c,("continue","force","moment")


def initial(c,mode):
    xy = np.array(c["axis"])*c["radius"]*.001
    a = np.radians(c["angles"])
    true = a+np.radians([0,.1]) if mode=="remount" else a
    obs = xy-np.array(c["axis"])*25e-6 if mode=="vision_bias" else xy
    return xy,true,obs,a


def pose(ref):
    return np.r_[ref[:3]+H*direction(ref[3:]),ref[3:]]


def first_depth(xy,a,f,goal):
    lo,hi = -.00045,goal
    if max(excess(xy,a,hi,f))<=0:
        return None
    for _ in range(20):
        mid = (lo+hi)/2
        if max(excess(xy,a,mid,f))>0:
            hi = mid
        else:
            lo = mid
    return hi


def rollout(args):
    exp,mode,c,methods,cfg,root = args
    model,f,xml = model_for(dict(cfg,friction=c["mu"],gap_m=c["gap"]*.001,
                                 kd_ns_m=10.4 if mode=="lag" else 8.),c["variant"])
    tag = f'{exp}_{mode}_{c["case"]:02}'
    (root/(tag+".xml")).write_text(xml)
    ep = json.loads(checked(ROOT/"configs/endpoints.json",cfg["endpoint_sha256"]).read_bytes())["peg"]
    lim = Bounds(**json.loads((ROOT/"configs/envelope_v1.json").read_bytes())["example_limits"])
    dt = model.opt.timestep
    stride = round(.02/dt)
    xy,true,obs,a = initial(c,mode)
    results,plans,events = [],[],[]
    for method in methods:
        name = tag+"_"+method
        data = mj.MjData(model)
        start = np.r_[xy,.00545,true]
        data.qpos[:] = data.ctrl[:] = pose(start)
        U = np.inf if c["budget"] is None else c["budget"]*1e-6
        t = perf_counter_ns()
        pick,opts = choose(obs,a,0 if exp=="C" else U,f,cfg,"minimum" if exp=="C" else method,mode=="equal")
        ms = (perf_counter_ns()-t)*1e-6
        for o in opts:
            plans.append(dict(id=name,chosen=o is pick,**o))
        if pick is None:
            raise ValueError("no executable action in registered design")
        shift = np.array([pick["ux"],pick["uy"]])
        angle = a*(1-pick["frac"])
        pred = first_depth(obs+shift,angle,f,cfg["goal_m"])
        # Relative center/angle increments. The true remount offset is never corrected by oracle.
        base = np.r_[obs,.00545,a]
        delta = pose(start)-pose(base)
        ref = base.copy()
        rot = int(20*pick["frac"])
        wait = 20 if mode=="equal" else rot
        trace = []
        branch = None
        correction = np.zeros(2)
        unload = remaining = held = 0
        feedback_ms = 0.
        stop = "timeout"
        phases = []
        for j in range(400):
            t = perf_counter_ns()
            phase = "sense_plan"
            if j<5:
                pass
            elif j<5+wait:
                phase = "orient" if j<5+rot else "idle"
                ref[3:] = a+(angle-a)*min(1,(j-4)/max(rot,1))
            elif j<5+wait+pick["ticks"]:
                phase = "center"
                ref[:2] = obs+shift*(j-4-wait)/pick["ticks"]
            else:
                past = trace[j-2][0]
                if exp=="C" and branch is None:
                    tip = past[:3]-H*direction(past[3:5])
                    F,M = past[15:18],past[18:21]
                    answer = recover(tip[:2],past[3:5],.005-tip[2],f,F,M if method=="moment" else None)
                    if answer:
                        act,err = answer
                        if method=="continue":
                            act = "continue"
                        branch = dict(action=act,decision_s=j*.02,available_sample_s=(j-2)*.02,
                                      mismatch=err,force_n=np.linalg.norm(F),moment_nm=np.linalg.norm(M))
                        if act!="continue":
                            unload = 5 if act=="unload" else 0
                            correction = -tip[:2]*min(1.,.0002/max(np.linalg.norm(tip[:2]),1e-12))
                            remaining = 10
                if unload:
                    ref[2] += .00002
                    unload -= 1
                    phase = "unload"
                elif remaining:
                    ref[:2] += correction/10
                    remaining -= 1
                    phase = "correct"
                else:
                    phase = "hold" if ref[2]<=.005-cfg["goal_m"]+1e-13 else "insert"
                    ref[2] = max(.005-cfg["goal_m"],ref[2]-.00002)
            ctrl = pose(ref)+delta
            elapsed = (perf_counter_ns()-t)*1e-6
            feedback_ms = max(feedback_ms,elapsed)
            if (j==5 and ms>=50) or elapsed>=20:
                stop = "deadline"
                break
            rows = segment(model,data,ctrl[None],updates=1)
            phases.append(phase)
            trace.append(rows[:-1])
            if min(loads(rows[:,15:21]*[1,-1,-1,1,-1,-1]).margins(lim).values())<0:
                stop = "load"
                break
            if np.max(np.linalg.norm(rows[:,3:5]-rows[:,13:15],axis=1))>np.radians(.6):
                stop = "tracking"
                break
            n = direction(rows[:,3:5])
            depth = .005-rows[:,2]+H*n[:,2]
            engage = depth-f.axial_m-R*np.linalg.norm(n[:,:2],axis=1)
            hit = (depth>=ep["target_m"])&(engage>=cfg["engage_m"])
            held = held+stride if hit.all() else stride-np.flatnonzero(~hit)[-1]
            if held*dt>=ep["hold_s"]:
                stop = "held"
                break
        raw = np.vstack([*trace,rows[-1]])
        depth,valid,gap,span = measure(raw[:,:5],raw[:,-1],f,ep)
        n = direction(raw[:,3:5])
        rim = depth-f.axial_m-R*np.linalg.norm(n[:,:2],axis=1)
        reached = np.flatnonzero(depth>=ep["target_m"])
        dwell = round(ep["hold_s"]/dt)+1
        center_ok = bool(len(raw)>=dwell and valid.all() and len(reached) and
                         (depth[reached[0]:]>=ep["target_m"]).all() and len(raw)-reached[0]>=dwell)
        w = raw[:,15:21]*[1,-1,-1,1,-1,-1]
        lateral = np.linalg.norm(w[:-1,:2],axis=1)
        touch = np.flatnonzero(np.linalg.norm(w[:-1,:3],axis=1)>0)
        first = touch[0] if len(touch) else None
        if branch:
            k = round(branch["decision_s"]/dt)
            branch["prefix"] = sha256(raw[:k].tobytes()).hexdigest()
            events.append(dict(id=name,**branch))
        paths = {}
        for key,h in (("tip",-H),("center",0),("wrist",H)):
            p = raw[:,:2]+h*n[:,:2]
            paths[key+"_path_mm"] = np.linalg.norm(np.diff(p,axis=0),axis=1).sum()*1000
            paths[key+"_max_mm"] = np.linalg.norm(p-p[0],axis=1).max()*1000
        np.savez_compressed(root/(name+".npz"),trace=raw,phase=phases)
        peak = loads(w)
        func = center_ok and stop=="held" and np.all(rim[-dwell:]>=cfg["engage_m"])
        stats = dict(id=name,experiment=exp,mode=mode,method=method,**c,**pick,**paths,stop=stop,
                     center_ok=center_ok,qualified=bool(func),plan_ms=ms,feedback_ms=feedback_ms,
                     time_s=(len(raw)-1)*dt,first_m=depth[first] if first is not None else None,
                     predicted_first_m=pred,min_margin_m=-gap.max(),depth_m=depth[-1],engage_m=rim[-1],
                     tracking_deg=np.degrees(np.linalg.norm(raw[:,3:5]-raw[:,13:15],axis=1).max()),
                     travel_deg=np.degrees(np.linalg.norm(np.diff(raw[:,3:5],axis=0),axis=1).sum()),
                     lateral_ns=lateral.sum()*dt,contact_s=len(touch)*dt,action=(branch or {}).get("action",""),
                     after_s=None if first is None else (len(raw)-1-first)*dt,**peak._asdict())
        if len(reached):
            stats.update({"reach_"+k:v for k,v in loads(w[:reached[0]+1])._asdict().items()})
        for phase in set(phases):
            stats[phase+"_s"] = phases.count(phase)*.02
        results.append(stats)
    return results,plans,events


def run():
    with record_run("path_v53",CFG) as rec:
        jobs = list(design())
        _write_json(rec.path/"design.json",jobs)
        (rec.path/"protocol.md").write_bytes(PROTOCOL.read_bytes())
        eps,plans,events = [],[],[]
        with ProcessPoolExecutor(7) as pool:
            for r,p,e in pool.map(rollout,[(*j,rec.parameters,rec.path) for j in jobs]):
                eps.extend(r)
                plans.extend(p)
                events.extend(e)
                for filename,table in (("episodes",eps),("plans",plans),("events_branch",events)):
                    if table:
                        save(rec.path/(filename+".csv"),table)
        rec.summary.update(starts=len(eps),qualified=sum(e["qualified"] for e in eps))
    print(rec.path)


if __name__=="__main__":
    run()
