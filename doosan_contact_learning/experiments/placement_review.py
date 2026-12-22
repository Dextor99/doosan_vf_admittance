"""T32d offline D-slot regression, with a separate physical endpoint."""
from concurrent.futures import ProcessPoolExecutor
import json
from time import perf_counter_ns

import numpy as np

from contact_sim.placement import SlotRun
from policy.placement import MENU, commands, decide, features, follow
from policy.surface import radius
from .placement import design, restore, ROLES
from .identify import checked
from .recheck import archive
from .records import ROOT, record_run, _sha256, _write_json
from .peg_dual import save

CONFIG = ROOT/"configs"/"placement_review.json"


def loads(trace):
    if trace.shape!=(400,16) or not np.isfinite(trace).all():
        raise ValueError("invalid first action")
    return np.column_stack([np.linalg.norm(trace[:,s:s+3],axis=1) for s in (7,10)])


def samples(folder):
    view = json.loads((folder/"view.json").read_bytes())
    for k,d in commands(view).items():
        t = np.load(folder/(k+".npy"))
        yield features(view,d),loads(t).reshape(5,80,2),t


def fit(folders,target):
    x,y = [],[]
    for folder in folders[ROLES[0]]:
        for vector,values,_ in samples(folder):
            x.append(vector)
            y.append(values.mean(axis=1).ravel())
    w,_,rank,sv = np.linalg.lstsq(x,y,rcond=None)
    errors = []
    for folder in folders[ROLES[1]]:
        family = []
        for vector,values,_ in samples(folder):
            pred = np.maximum((vector@w).reshape(5,2),0.)
            family.append(abs(values-pred[:,None,:]).max(axis=(0,1)))
        errors.append(np.max(family,axis=0))
    return dict(weights=w,radius=radius(errors,target),rank=int(rank),condition=float(sv[0]/sv[-1]))


def label(run,ep,p1):
    result = run.outcome(ep)
    t = np.asarray(run.trace)
    peak = np.linalg.norm(t[:,7:10],axis=1).max()
    cost = peak/run.cfg["max_force_n"]+result["final_position_error_m"]/ep["seat_m"]
    success = result["constrained"]
    if not success and not result["failure"]:
        result["failure"] = "timeout"
    return dict(**result,p0=0.,p1=p1,peak_n=peak,Y=result["ph"]-.02*cost-2*int(not success),E=int(success))


def finish(run,ep):
    for _ in range(4):
        if run.failure:
            break
        cmd = follow(run.view())
        if cmd is None:
            run.failure = "invalid_observation"
            break
        run.advance(cmd)
    return run.outcome(ep)


def evaluate(job):
    cfg,f,ep,src,dest,model = job
    name = f["group_id"]
    folder = dest/name
    folder.mkdir()
    run = SlotRun(cfg,f)
    restore(run,src/name)
    view = run.view()
    menu = commands(view)
    start = perf_counter_ns()
    checks,choices = decide(view,cfg,model)
    elapsed_ms = (perf_counter_ns()-start)*1e-6
    if choices!=decide(view,cfg,model,reversed(MENU))[1]:
        raise ValueError("candidate order drift")
    screen, outcomes, episodes = [],[],[]
    for k,d in menu.items():
        trace = np.load(src/name/(k+".npy"))
        values = loads(trace)
        pred = checks[k]["predicted"]
        errors = abs(values.reshape(5,80,2)-pred[:,None,:])
        cover = errors.max(axis=(0,1))<=model["radius"]
        rmse = np.sqrt(((values.reshape(5,80,2).mean(axis=1)-pred)**2).mean(axis=0))
        peak = values.max(axis=0)
        grid = values[::80].max(axis=0)
        legal = ((trace[:,3]<=0)|(trace[:,14]<=cfg["penetration_m"])) & (trace[:,13]<=cfg["penetration_m"])
        path = np.linalg.norm(trace[:,1:3],axis=1)
        actual = (np.all(legal) and max(path)<=cfg["max_offset_m"] and
                  peak[0]<=cfg["max_force_n"] and peak[1]<=cfg["max_moment_nm"])
        allowed = checks[k]["allowed"]
        screen.append(dict(group_id=name,action=k,allowed=allowed,actual_ok=bool(actual),
                           contact=bool(trace[:,15].any()),margin=checks[k]["margin"],
                           force_cover=cover[0],moment_cover=cover[1],peak_n=peak[0],peak_nm=peak[1],
                           grid_gap_n=peak[0]-grid[0],grid_gap_nm=peak[1]-grid[1],
                           rmse_n=rmse[0],rmse_nm=rmse[1]))
        if not allowed:
            continue
        restore(run,src/name)
        run.advance(d)
        np.testing.assert_array_equal(np.asarray(run.trace)[80:],trace)
        p1 = run.outcome(ep)["ph"]
        finish(run,ep)
        outcomes.append(dict(group_id=name,first=k,**label(run,ep,p1)))
        np.save(folder/(k+".npy"),run.trace)
    if outcomes:
        mean = np.mean([r["Y"] for r in outcomes])
        for r in outcomes:
            r["A"] = r["Y"]-mean
    for method in ("B0","G","B1","B2","P","B0_half_dt"):
        half = method=="B0_half_dt"
        rollout = SlotRun(dict(cfg,dt_s=cfg["dt_s"]/2 if half else cfg["dt_s"]),f)
        rollout.advance((0.,0.,0.),.02)
        obs = rollout.view()
        first = "straight" if method.startswith("B0") else decide(obs,cfg,model)[1].get(method)
        if first:
            rollout.advance(commands(obs)[first])
            finish(rollout,ep)
        else:
            rollout.failure = "empty"
        episodes.append(dict(group_id=name,method=method,first=first,**rollout.outcome(ep)))
        np.save(folder/("episode_"+method+".npy"),rollout.trace)
    state = dict(group_id=name,allowed=len(outcomes),elapsed_ms=elapsed_ms,**choices,
                 force_cover=all(s["force_cover"] for s in screen),
                 moment_cover=all(s["moment_cover"] for s in screen))
    return state,screen,outcomes,episodes


def controls(cfg,ep,dest):
    results = []
    for case,x,yaw,segments in (("aligned",0.,0.,5),("reversed",0.,np.pi,5),
                                ("bridged",.0003,0.,5),("short_hold",0.,0.,3)):
        f = dict(x_m=x,y_m=0.,yaw_rad=yaw,clearance_m=.00015,bias_m=0.,seed=cfg["seed"]+100,friction=.15)
        run = SlotRun(cfg,f)
        run.advance((0.,0.,0.),.02)
        for z in [.00125,.00125,.0008,0.,0.][:segments]:
            run.advance((0.,0.,z))
        r = run.outcome(ep)
        if r["constrained"]!=(case=="aligned") or r["completed"]:
            raise ValueError("invalid physical control")
        np.save(dest/(case+".npy"),run.trace)
        results.append(dict(case=case,**r))
    return results


def run():
    with record_run("placement_review",CONFIG) as rec:
        spec = rec.parameters
        if any(spec[k] is not False for k in ("diagnostic","training","action_release")):
            raise ValueError("offline only")
        src = ROOT/"outputs"/"placement"/spec["source"]
        cfg = archive(src,spec["source_hash"],"placement")["parameters"]
        ep = json.loads(checked(ROOT/"configs"/"endpoints.json",cfg["endpoints_sha256"]).read_bytes())["placement"]
        families = list(design(cfg))
        if families!=json.loads((src/"plan.json").read_bytes()):
            raise ValueError("plan mismatch")
        folders = {r:[src/f["group_id"] for f in families if f["split_role"]==r] for r in ROLES}
        model = fit(folders,spec["target"])
        _write_json(rec.path/"model.json",{k:v.tolist() if isinstance(v,np.ndarray) else v for k,v in model.items()})
        rec.event("frozen",_sha256(rec.path/"model.json"))
        jobs = [(cfg,f,ep,src,rec.path,model) for f in families if f["split_role"]=="validation"]
        with ProcessPoolExecutor(max_workers=8) as pool:
            data = list(pool.map(evaluate,jobs))
        states = [r[0] for r in data]
        save(rec.path/"states.csv",states)
        for i,key in enumerate(("screen","outcomes","episodes"),1):
            save(rec.path/(key+".csv"),[row for part in data for row in part[i]])
        save(rec.path/"controls.csv",controls(cfg,ep,rec.path))
        rec.summary.update(validation=len(states),allowed=sum(s["allowed"] for s in states),
                           covered=sum(s["force_cover"] and s["moment_cover"] for s in states),
                           constrained=sum(r["constrained"] for part in data for r in part[2]),
                           released=False,training=False,action_release=False)
    return rec.path


if __name__=="__main__":
    print(run())
