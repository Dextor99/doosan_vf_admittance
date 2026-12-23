"""Independent chamfer/friction grid and frozen one-factor perturbations for V5.4."""
import argparse
from concurrent.futures import ProcessPoolExecutor
from hashlib import sha256
from math import cos,sin,pi
import numpy as np
from .mm_paired import ROOT,World,save,record_run

CFG = ROOT/"configs/peg_factorial.json"
PROTOCOL = ROOT/"docs/reviews/20261223_peg_factorial_protocol.md"
METHODS = ("vision","current","filtered","moment","history","current4","filtered4",
           "moment4","long","adaptive","active","probe")
STRESS = ("baseline","parallel","opposite","normal","oblique","control","lag","drift","unseen")
NUMERIC = ("original","half","mesh","stiff","soft")


def design(cfg,batch):
    if batch not in ("main","stress","numeric"):
        raise ValueError(batch)
    for mm in cfg["camera_mm"]:
        if batch!="main" and mm<3:
            continue
        for b in range(cfg["directions"] if mm else 1):
            if batch=="numeric" and b>1:
                continue
            for i,h in enumerate(cfg["chamfers_mm"]):
                for j,mu in enumerate(cfg["friction"]):
                    if batch=="stress" and (2*i+j)!=b%4:
                        continue
                    variants = {"main":("first","repeat"),"stress":STRESS,"numeric":NUMERIC}[batch]
                    for variant in variants:
                        a = b*pi/4
                        shifts = dict(parallel=0,opposite=pi,normal=pi/2,oblique=pi/4,unseen=3*pi/4)
                        dx,dy = (cos(a+shifts[variant]),sin(a+shifts[variant])) if variant in shifts else (0.,0.)
                        name = f"{mm}_{b}_{i}_{j}"
                        seed = (cfg["check_seed"] if batch=="stress" else
                                cfg["replicate_seed"] if variant=="repeat" else cfg["seed"])
                        yield dict(parent=name+"_"+variant,geometry=name,variant=variant,seed=seed,task="P",
                            block=b,camera_mm=mm,mu=.24 if variant=="unseen" else mu,
                            chamfer_mm=1.5 if variant=="unseen" else h,yaw=0.,
                            profile=variant if variant in ("lag","drift") else "base",
                            mount_x=dx,mount_y=dy,error_x=mm*cos(a)+dx,error_y=mm*sin(a)+dy)


def settings(cfg,c):
    variant = c["variant"]
    return dict(cfg,seed=c["seed"],dt_ms=.5 if variant=="half" else cfg["dt_ms"],
                control_lag_ms=40 if variant=="control" else 0,
                P=dict(cfg["P"],segments=48 if variant=="mesh" else 32,
                       solref_s={"stiff":.003,"soft":.008}.get(variant,.005)))


def extra(tr,c,dt):
    depth = -tr[:,2]
    after = depth>c["chamfer_mm"]
    dwell = (tr[:,18]==5)&(depth<15)
    lag = round(.1/dt)
    stall = dwell[lag:]&dwell[:-lag]&(abs(depth[lag:]-depth[:-lag])<1)
    return dict(pen_mm=tr[:,21].max(),throat_pen_mm=tr[after,21].max(initial=0.),
                deep_pen_mm=tr[depth>=10,21].max(initial=0.),stall_s=stall.sum()*dt,
                tracking_mm=np.linalg.norm(tr[:,:3]-tr[:,3:6],axis=1).max(),
                entered=bool(after.any()),progress_mm=depth.max())


def simulate(job):
    cfg,c,root,batch = job
    w = World(settings(cfg,c),c)
    folder = root/c["parent"]
    folder.mkdir()
    methods = METHODS if batch=="main" else (("vision","current","moment","moment4","long","adaptive","active")
        if batch=="stress" else ("vision","moment","moment4","long"))
    rows,files = [],{}
    for method in methods:
        tr,r = w.run(method)
        digest = sha256(tr.tobytes()).hexdigest()
        if digest not in files:
            files[digest] = method
            np.savez_compressed(folder/(method+".npz"),trace=tr)
        dot = r["move_x"]*c["error_x"]+r["move_y"]*c["error_y"]
        rows.append(dict(**c,**r,**extra(tr,c,w.dt),wrong=dot>1e-8,trace=files[digest],digest=digest,
                         prefix=sha256(tr[:w.k].tobytes()).hexdigest()))
    if len({r["prefix"] for r in rows})!=1:
        raise ValueError("fork mismatch")
    return rows


def run(batch):
    with record_run("peg_factorial_"+batch,CFG) as rec:
        (rec.path/"protocol.md").write_bytes(PROTOCOL.read_bytes())
        jobs = [(rec.parameters,c,rec.path,batch) for c in design(rec.parameters,batch)]
        with ProcessPoolExecutor(9) as pool:
            rows = []
            for i,group in enumerate(pool.map(simulate,jobs)):
                rows.extend(group)
                if i%20==19:
                    save(rec.path/"episodes.csv",rows)
        save(rec.path/"episodes.csv",rows)
        rec.summary.update(parents=len(jobs),rows=len(rows),geometries=len({r["geometry"] for r in rows}))
    print(rec.path)


if __name__=="__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("batch",choices=("main","stress","numeric"))
    run(parser.parse_args().batch)
