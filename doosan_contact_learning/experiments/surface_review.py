"""T32c fit, calibration and validation regressions. No R4 diagnostic or training."""
from concurrent.futures import ProcessPoolExecutor
import json
from time import perf_counter_ns

import numpy as np

from contact_sim.surface import SurfaceRun
from policy.surface import MENU, features, radius, decisions, assess, tolerance
from tasks.endpoints import surface
from .surface_prefix import PREFIXES
from .surface import plan, restore, branch, ROLES
from .peg_dual import save
from .recheck import archive
from .identify import checked
from .records import ROOT, record_run, _write_json, _sha256

CONFIG = ROOT/"configs"/"surface_review_v2.json"


def loads(trace):
    if trace.shape != (400,21) or not np.isfinite(trace).all():
        raise ValueError("incomplete development segment")
    return np.column_stack(((trace[:,10:13]*trace[:,17:20]).sum(axis=1),
                            np.linalg.norm(trace[:,13:16],axis=1)))


def samples(folder):
    view = json.loads((folder/"view.json").read_bytes())
    for name in MENU:
        trace = np.load(folder/(name+".npy"))
        yield view, name, loads(trace), np.linalg.norm(trace[:,10:13],axis=1).max()


def fit(folders, target, extra):
    def variants(folder):
        for path in [folder, *(extra/folder.name/k for k in PREFIXES)]:
            yield from samples(path)

    x,y,scales = [],[],[]
    for folder in folders[ROLES[0]]:
        for view, name, values, scale in variants(folder):
            x.append(features(view,name))
            y.append(values.reshape(5,80,2).mean(axis=1).ravel())
            scales.append(scale)
    weights, _, rank, sv = np.linalg.lstsq(x,y,rcond=None)
    residuals = []
    for folder in folders[ROLES[1]]:
        errors = []
        for view, name, values, _ in variants(folder):
            predicted = np.maximum((features(view,name)@weights).reshape(5,2),0.)
            errors.append(np.abs(values.reshape(5,80,2)-predicted[:,None,:]).max(axis=(0,1)))
        residuals.append(np.max(errors,axis=0))
    return dict(weights=weights, radius=radius(residuals,target), rank=int(rank),
                condition=float(sv[0]/sv[-1]), force_scale=float(max(scales)))


def endpoint(run, ep):
    result = surface(run.points, ep, run.dt)
    if run.failure:
        result.update(failure=run.failure, completed=False)
    result.pop("intervals_m")
    result["path_max_m"] = max(abs(p.path_error_m) for p in run.points)
    return result


def score(run, ep, settings, p0, p1):
    r = endpoint(run, ep)
    cost = r["rmse_n"]/ep["force_n"]+r["loss_fraction"]+r["path_max_m"]/ep["path_band_m"]
    value = r["ph"]-p0-settings["cost_weight"]*cost-settings["failure_weight"]*bool(r["failure"])
    return dict(**r, p0=p0, p1=p1, Y=value, E=int(r["completed"] and not r["failure"]))


def validate(job):
    folder, dest, cfg, fixture, model, ep, settings = job
    name = folder.name
    out = dest/name
    out.mkdir()
    start = restore(folder)
    view = start.view()
    before = perf_counter_ns()
    checks, choices = decisions(view, model, cfg)
    elapsed = (perf_counter_ns()-before)*1e-6
    if decisions(view,model,cfg,list(reversed(MENU))) != (checks,choices):
        raise ValueError("menu order changed ranking")
    p0 = endpoint(start,ep)["ph"]
    reports, outcomes, baselines = [], [], []
    for _, action, values, _ in samples(folder):
        margin, pred = assess(view,action,model,cfg)
        if margin != checks[action]:
            raise ValueError("screen drift")
        error = values.reshape(5,80,2)-pred[:,None,:]
        peak = values.max(axis=0)
        ok = peak[0] <= cfg["max_normal_n"] and peak[1] <= cfg["max_moment_nm"]
        path_peak = abs(np.load(folder/(action+".npy"))[:,2]).max()
        ok = ok and path_peak <= ep["path_band_m"]
        cover = np.abs(error).max(axis=(0,1)) <= model["radius"]
        grid = values[::80].max(axis=0)
        means = values.reshape(5,80,2).mean(axis=1)
        rmse = np.sqrt(((means-pred)**2).mean(axis=0))
        reports.append(dict(group_id=name,action=action,margin=margin,path_peak_m=path_peak,
                            tolerance=tolerance(view,action,model,cfg),allowed=margin>=0,actual_ok=bool(ok),
                            force_cover=bool(cover[0]),moment_cover=bool(cover[1]),
                            force_rmse_n=rmse[0],moment_rmse_nm=rmse[1],peak_n=peak[0],peak_nm=peak[1],
                            grid_gap_n=peak[0]-grid[0],grid_gap_nm=peak[1]-grid[1]))
        if margin < 0:
            continue
        run = restore(folder)
        np.testing.assert_array_equal(branch(run,action),np.load(folder/(action+".npy")))
        p1 = endpoint(run,ep)["ph"]
        sequence = [action]
        for n in (400,121):
            follow = decisions(run.view(),model,cfg)[1].get("B2")
            if not follow:
                run.failure = "empty"
                break
            sequence.append(follow)
            run.advance(n,MENU[follow])
            if run.failure:
                break
        np.save(out/(action+".npy"),run.trace)
        outcomes.append(dict(group_id=name, action=action, sequence="|".join(sequence),
                             **score(run,ep,settings,p0,p1)))
    if outcomes:
        mean = np.mean([o["Y"] for o in outcomes])
        for o in outcomes:
            o["A"] = o["Y"]-mean
    for method in ("B0","G","B1","B2","P","B0_half_dt"):
        half = method=="B0_half_dt"
        run = SurfaceRun(dict(cfg,dt_s=cfg["dt_s"]/2 if half else cfg["dt_s"]),fixture)
        scale = 2 if half else 1
        run.advance(80*scale,MENU["nominal"])
        seq = []
        for n in (400*scale,400*scale,120*scale+1):
            if run.failure:
                break
            a = "nominal" if method.startswith("B0") else decisions(run.view(),model,cfg)[1].get(method)
            if not a:
                run.failure = "empty"
                break
            seq.append(a)
            run.advance(n,MENU[a])
        np.save(out/("episode_"+method+".npy"),run.trace)
        baselines.append(dict(group_id=name, shape=fixture["shape"],method=method,
                              sequence="|".join(seq), **endpoint(run,ep)))
    state = dict(group_id=name,shape=fixture["shape"],allowed=len(outcomes),elapsed_ms=elapsed,**choices)
    for k in ("force_cover","moment_cover"):
        state[k] = all(r[k] for r in reports)
    return state, reports, outcomes, baselines


def run():
    with record_run("surface_review",CONFIG) as rec:
        settings = rec.parameters
        if any(settings[k] is not False for k in ("training","action_release","diagnostic")):
            raise ValueError("development only")
        src = ROOT/"outputs"/"surface"/settings["source"]
        cfg = archive(src,settings["source_hash"],"surface")["parameters"]
        ep = json.loads(checked(ROOT/"configs"/"endpoints.json",cfg["endpoints_sha256"]).read_bytes())["surface"]
        data = json.loads((src/"plan.json").read_bytes())
        if data["families"]!=list(plan(cfg)) or data["menu"]!={k:list(v) for k,v in MENU.items()}:
            raise ValueError("design drift")
        folders = {r:[src/f["group_id"] for f in data["families"] if f["split_role"]==r] for r in ROLES}
        extra = ROOT/"outputs"/"surface_prefix"/settings["prefix"]
        prev = archive(extra,settings["prefix_hash"],"surface_prefix")["parameters"]
        if any(prev[k]!=settings[k] for k in prev if k!="version"):
            raise ValueError("incompatible prefix source")
        cfg = dict(cfg,path_band_m=ep["path_band_m"])
        model = fit(folders,settings["target"],extra)
        _write_json(rec.path/"model.json",{k:v.tolist() if isinstance(v,np.ndarray) else v for k,v in model.items()})
        rec.event("model_frozen",_sha256(rec.path/"model.json"))
        jobs = [(src/f["group_id"],rec.path,cfg,f,model,ep,settings)
                for f in data["families"] if f["split_role"]=="validation"]
        with ProcessPoolExecutor(max_workers=6) as pool:
            results = list(pool.map(validate,jobs))
        states = [r[0] for r in results]
        save(rec.path/"states.csv",states)
        for i, key in enumerate(("screen","branches","episodes"),1):
            save(rec.path/(key+".csv"),[item for r in results for item in r[i]])
        rec.summary.update(groups=len(states),allowed=sum(s["allowed"] for s in states),
                           covered=sum(s["force_cover"] and s["moment_cover"] for s in states),
                           training=False,action_release=False,diagnostic=False)
    return rec.path


if __name__=="__main__":
    print(run())
