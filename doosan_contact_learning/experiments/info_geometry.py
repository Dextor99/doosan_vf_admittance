"""Separate judging a common action from rolling out the planner's own choice."""
from concurrent.futures import ProcessPoolExecutor
import numpy as np
from contact_sim.fixture import ChamferBore
from policy.path_v53 import choose,path_bounds,excess,normals
from .path_review import PATH
from .path_v53 import design,initial,rollout
from .route_b_fork import config
from .info_peg import CFG,PROTOCOL
from .check_v53 import verify,read
from .records import record_run,_write_json
from .peg_dual import save


def common(cfg):
    verify(PATH,"path_v53")
    jobs = {(mode,c["case"]):c for exp,mode,c,_ in design() if exp=="B"}
    table,closed = [],[]
    seen = {}
    for e in read(PATH/"episodes.csv"):
        if e["experiment"]!="B":
            continue
        mode,i = e["mode"],int(e["case"])
        c = jobs[mode,i]
        _,_,obs,a = initial(c,mode)
        f = ChamferBore(bore_radius_m=.005+c["gap"]*.001)
        angle = a*(1-float(e["frac"]))
        u = np.array([float(e["ux"]),float(e["uy"])])
        key = mode,i,e["frac"],*u
        touch = float(e["contact_s"])>0
        closed.append({k:e[k] for k in ("id","case","method","mode","clear","contact_s","qualified","time_s","lateral_ns")})
        if key in seen:
            if seen[key]!=touch:
                raise ValueError("inconsistent identical action")
            continue
        seen[key] = touch
        g = max(excess(obs+u,angle,cfg["goal_m"],f))
        for method in ("select","robust"):
            residual = max(normals(f)@u-path_bounds(obs,angle,f,cfg,method=="robust"))
            clear = residual<=1e-12
            if e["method"]==method and clear!=(e["clear"]=="True"):
                raise ValueError("inconsistent clearance")
            table.append(dict(id=e["id"],mode=mode,case=i,method=method,frac=e["frac"],ux=u[0],uy=u[1],
                touch=touch,residual_um=residual*1e6,status="clear" if clear else "interference" if g>0 else "unknown",
                missed=clear and touch,rejected=not clear and not touch))
    return table,closed


def sample(seed):
    rng = np.random.default_rng(seed)
    for i in range(24):
        theta = rng.uniform(.3,2.4)
        az = rng.uniform(-np.pi,np.pi)
        offset = az+rng.uniform(-.5,.5)
        yield dict(case=i,radius=rng.uniform(.31,.49),axis=(np.cos(offset),np.sin(offset)),
            angles=(-theta*np.sin(az),theta*np.cos(az)),budget=rng.uniform(0,100),gap=.45,mu=.3,variant="base")


def run():
    with record_run("info_geometry",CFG) as rec:
        (rec.path/"protocol.md").write_bytes(PROTOCOL.read_bytes())
        cfg = config("path_v53")
        table,closed = common(cfg)
        save(rec.path/"candidates.csv",table)
        save(rec.path/"closed.csv",closed)
        cases = list(sample(rec.parameters["seed"]))
        _write_json(rec.path/"design.json",cases)
        fit = []
        for threshold in (0,.75,1.5,2.25,3.):
            cfg["fixed_threshold_deg"] = threshold
            opts = [choose(*initial(c,"cycle")[2:],c["budget"]*1e-6,ChamferBore(bore_radius_m=.00545),
                           cfg,"fixed")[0] for c in cases[:12]]
            fit.append(dict(threshold=threshold,unconfirmed=sum(not p["clear"] for p in opts),
                            cost=sum(p["cost"] for p in opts)))
        cfg["fixed_threshold_deg"] = min(fit,key=lambda r:(r["unconfirmed"],r["cost"],r["threshold"]))["threshold"]
        save(rec.path/"fit.csv",fit)
        _write_json(rec.path/"controller.json",cfg)
        jobs = [("G","cycle",c,("fixed","select"),cfg,rec.path) for c in cases[12:]]
        with ProcessPoolExecutor(4) as pool:
            rows = [e for eps,_,_ in pool.map(rollout,jobs) for e in eps]
        save(rec.path/"episodes.csv",rows)
        rec.summary.update(starts=len(rows),threshold=cfg["fixed_threshold_deg"],pairs=len(table)//2)
    print(rec.path)


if __name__=="__main__":
    run()
