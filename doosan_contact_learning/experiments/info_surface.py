"""Interval union audit and two continuations from a shared surface state."""
from itertools import product
from concurrent.futures import ProcessPoolExecutor
import numpy as np
from .route_b_fork import SurfaceRun,endpoint,config,DT
from .fork_endpoints import PULSE
from .info_peg import CFG,PROTOCOL
from .records import record_run,_write_json
from .peg_dual import save


def coverage(tr,ep,k=320):
    """World arc in metres. Reconstruct qualifying intervals independently."""
    arc = tr[:,16]
    force = (tr[:,10:13]*tr[:,17:20]).sum(axis=1)
    err = force-ep["force_n"]
    length = ep["length_m"]
    valid = ((tr[:,20]>0)&(abs(err)<=ep["force_band_n"]+1e-12)&(abs(tr[:,2])<=ep["path_band_m"])&
             (arc>=0)&(arc<=length))
    spans = []
    def covered(x):
        return sum(max(0,min(b,x)-a) for a,b in spans)
    limit = length*(1-ep["coverage"])
    first_gap = first_bound = None
    suffix = np.minimum.accumulate(arc[::-1])[::-1]
    for i in range(1,len(arc)):
        a,b = sorted((arc[i-1],arc[i]))
        if valid[i-1] and valid[i] and 0<b-a<=ep["max_step_m"]+1e-12:
            merged = []
            for l,h in sorted(spans+[[a,b]]):
                if merged and l<=merged[-1][1]:
                    merged[-1][1] = max(h,merged[-1][1])
                else:
                    merged.append([l,h])
            spans = merged
        x = np.clip(arc[i],0,length)
        if first_gap is None and x-covered(x)>limit+1e-12:
            first_gap = i*DT
        # Lower bound on missed arc given the actual future minimum arc, offline only.
        left = np.clip(suffix[i],0,length)
        if first_bound is None and left-covered(left)>limit+1e-12:
            first_bound = i*DT
        if i==k:
            front = np.clip(max(arc[:k+1]),0,length)
            early = covered(length)
    back = covered(front)-early
    return dict(front_mm=front*1000,early_mm=early*1000,miss_mm=(front-early)*1000,
                new_mm=(covered(length)-early-back)*1000,back_mm=back*1000,
                final_mm=covered(length)*1000,gap_s=first_gap,bound_s=first_bound,
                reverse_mm=np.maximum(-np.diff(arc[k:]),0).sum()*1000,
                early_rmse=np.sqrt(np.mean(err[:k]**2)),arc_mm=arc[-1]*1000)


def adjust(x):
    return "ease" if x>.33 else "press" if x<.27 else "maintain"


def choices(v):
    w = np.array([p["wrench"] for p in v["wrist"]["values"]])
    t = np.array(v["wrist"]["relative_s"])
    if w.shape!=(8,6) or max(t)>-.002:
        raise ValueError("invalid causal history")
    f = -w[:,2]
    slope = (t-t.mean())@(f-f.mean())/np.sum((t-t.mean())**2)
    forecast = f[-1]+.002*slope
    return dict(base="maintain",current=adjust(f[-1]),filtered=adjust(f.mean()),trend=adjust(forecast),
                moment=adjust(forecast) if np.linalg.norm(w[-1,3:])<=.0005 else "maintain",
                last_n=f[-1],mean_n=f.mean(),slope_n_s=slope)


def trial(args):
    root,novel,level,sign,rep = args
    name = f"pulse_{level}_{sign}_{rep}"
    folder = root/(("new_" if novel else "old_")+name)
    folder.mkdir()
    bias = sign*((.115,.125) if novel else (.12,.13))[level]
    seed = (937110 if novel else 533000)+4*level+sign+1+rep
    radius = (.17 if novel else .15)-.01*rep
    ep = config("endpoints")["surface"]
    run = SurfaceRun(config("surface"),dict(seed=seed,slope_rad=0.,radius_m=radius,
        offset_m=0.,bias_rad=0.,friction=.02))
    idx = run.model.body("head").id
    common = (.048,.3,0.)
    for j in range(80):
        run.data.xfrc_applied[idx,2] = bias*(j+1)/80
        run.advance(1,common)
    snap = run.snapshot()
    view = run.view()
    _write_json(folder/"visible.json",view)
    rows = []
    for action,target in (("ease",.26),("maintain",.3),("press",.34)):
        r = SurfaceRun.restore(snap)
        r.advance(240,(.048,target,0.))
        r.data.xfrc_applied[idx,2] = 0.
        post = r.snapshot()
        for sweep in (False,True):
            branch = SurfaceRun.restore(post)
            branch.advance(240,(-.048,.30,0.) if sweep else common)
            branch.advance(441,common)
            original = endpoint(branch,ep)
            if not novel and not sweep:
                with np.load(PULSE/name/(action+".npz")) as data:
                    np.testing.assert_array_equal(data["trace"],np.asarray(branch.trace))
            branch.advance(800,common)
            result = endpoint(branch,dict(ep,deadline_s=.45))
            tr = np.asarray(branch.trace)
            np.savez_compressed(folder/f"{action}_{int(sweep)}.npz",trace=tr)
            stats = coverage(tr,ep)
            np.testing.assert_allclose(stats["final_mm"],result["ph"]*10,atol=1e-10)
            rows.append(dict(parent=folder.name,novel=novel,level=level,sign=sign,rep=rep,
                             action=action,sweep=sweep,original=original["completed"],completed=result["completed"],
                             failure=result["failure"],**stats,**choices(view)))
    return rows


def run():
    with record_run("info_surface",CFG) as rec:
        (rec.path/"protocol.md").write_bytes(PROTOCOL.read_bytes())
        jobs = [(rec.path,*x) for x in product((False,True),(0,1),(-1,1),(0,1))]
        with ProcessPoolExecutor(6) as pool:
            rows = [r for group in pool.map(trial,jobs) for r in group]
        save(rec.path/"branches.csv",rows)
        rec.summary.update(starts=len(rows),completed=sum(r["completed"] for r in rows))
    print(rec.path)


if __name__=="__main__":
    run()
