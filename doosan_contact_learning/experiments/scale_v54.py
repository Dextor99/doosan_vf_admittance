"""V5.4 millimetre pilot, no hardware interface."""
from concurrent.futures import ProcessPoolExecutor
from math import pi,cos,sin
import numpy as np
from contact_sim.mm_v54 import simulate
from .records import ROOT,record_run
from .peg_dual import save

CFG = ROOT/"configs/scale_v54.json"
PROTOCOL = ROOT/"docs/reviews/20261223_scale_v54_protocol.md"
METHODS = ("vision","search","single","zero","repeat","endpoint")


def design(cfg):
    for b in range(cfg["blocks"]):
        angle = b*2*pi/cfg["blocks"]
        rng = np.random.default_rng([cfg["seed"],b])
        mount,track = rng.uniform(-pi,pi,2)
        mu = rng.uniform(.15,.35)
        for profile,p in cfg["profiles"].items():
            for camera in cfg["camera_mm"]:
                for task in ("P","I","S"):
                    mx,my = p["mount_mm"]*cos(mount),p["mount_mm"]*sin(mount)
                    tx,ty = p["tracking_mm"]*cos(track),p["tracking_mm"]*sin(track)
                    yield dict(parent=f"{task}_{b}_{profile}_{camera}",task=task,block=b,
                          profile=profile,camera_mm=camera,mu=mu,yaw=(-1)**b*p["yaw_deg"]*pi/180,
                          camera_x=camera*cos(angle),camera_y=camera*sin(angle),
                          mount_x=mx,mount_y=my,track_x=tx,track_y=ty,
                          error_x=camera*cos(angle)+mx+tx,error_y=camera*sin(angle)+my+ty)


def evaluate(tr,events,ok,reason,cfg):
    dt = cfg["dt_ms"]*.001
    load = np.linalg.norm(tr[:,6:9],axis=1)
    valid = events[np.isfinite(events[:,2])]
    return dict(completed=ok,reason=reason,time_s=tr[-1,15],peak_n=load.max(),
                peak_nm=np.linalg.norm(tr[:,9:12],axis=1).max(),impulse_ns=load[:-1].sum()*dt,
                triggers=len(events),unmatched=len(events)-len(valid),
                delay_ms=np.mean(valid[:,0]-valid[:,2])*1000 if len(valid) else None,
                command_over_mm=np.mean(valid[:,3]-valid[:,5]) if len(valid) else None,
                tool_over_mm=np.mean(valid[:,4]-valid[:,6]) if len(valid) else None,
                depth_mm=-tr[-1,2],travel_mm=np.linalg.norm(np.diff(tr[:,3:5],axis=0),axis=1).sum())


def batch(args):
    cfg,c,root = args
    folder = root/c["parent"]
    folder.mkdir()
    rows = []
    for method in METHODS:
        tr,events,ok,reason = simulate(cfg,c,method)
        np.savez_compressed(folder/(method+".npz"),trace=tr,events=events)
        rows.append(dict(**c,method=method,**evaluate(tr,events,ok,reason,cfg)))
    return rows


def run():
    with record_run("scale_v54",CFG) as rec:
        (rec.path/"protocol.md").write_bytes(PROTOCOL.read_bytes())
        cfg = rec.parameters
        jobs = [(cfg,c,rec.path) for c in design(cfg) if c["task"]!="S"]
        with ProcessPoolExecutor(9) as pool:
            rows = []
            for group in pool.map(batch,jobs):
                rows.extend(group)
                save(rec.path/"episodes.csv",rows)
        rec.summary.update(episodes=len(rows),completed=sum(r["completed"] for r in rows))
    print(rec.path)


if __name__=="__main__":
    run()
