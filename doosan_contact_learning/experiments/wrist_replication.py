"""New paired mount conditions, no learned choices or hardware API."""
from concurrent.futures import ProcessPoolExecutor
from hashlib import sha256
import numpy as np
import mujoco as mj
from contact_sim.wrist_pair import plant,step
from .route_b_fork import yr,config
from .records import ROOT,record_run,_write_json
from .peg_dual import save

CFG = ROOT/"configs/wrist_v53.json"
PROTOCOL = ROOT/"docs/reviews/20261223_wrist_replication_protocol.md"
MENU = ("maintain","plus","minus")
FORK = 580


def design(cfg):
    rng = np.random.default_rng(cfg["seed"])
    for family in cfg["families"]:
        for block in range(cfg["blocks"]):
            mag = rng.uniform(.0345,.0385)
            x = rng.uniform(37e-6,44e-6)-(35e-6 if family=="weak_contact" else 0.)
            y = rng.uniform(-15e-6,15e-6)
            mu = rng.uniform(.13,.30)
            shear = (-1)**block*rng.uniform(18e-6,42e-6) if family in ("shear","skew") else 0.
            yaw = rng.uniform(-.004,.004) if family=="skew" else 0.
            for sign in (-1,1):
                yield dict(parent=f"{family}_{block}_{sign}",family=family,block=block,sign=sign,
                           x=x,y=y,mu=mu,shear=shear,tool_yaw=yaw,offset=sign*mag)


def trial(args):
    root,c = args
    folder = root/c["parent"]
    folder.mkdir()
    cfg,ep = config("placement"),config("endpoints")["placement"]
    m,source = plant(cfg,c)
    (folder/"plant.xml").write_text(source)
    d = mj.MjData(m)
    mount = np.array([0.,0.,0.,c["offset"]])
    target = np.array([c["x"],c["y"],.00025,c["tool_yaw"]])
    d.qpos[:] = np.r_[target+mount,target]
    prefix = []
    for i in range(FORK):
        target[2] = .00025-min(.000265,max(i-80,0)*.000000625)
        target[1] = c["y"]+max(0,i-460)*c["shear"]/120
        prefix.append(step(m,d,target,mount))
    snap = yr.snapshot(m,d)
    rows = []
    for action,delta in zip(MENU,(0.,.03,-.03)):
        d = yr.restore(m,snap)
        trace = prefix.copy()
        up = target.copy()
        up[2] = .00015
        rotate = np.array([0.,0.,.00015,c["tool_yaw"]+delta])
        seat = rotate.copy()
        seat[2] = -.003
        for a,b,n in ((target,up,80),(up,rotate,320),(rotate,seat,1400),(seat,seat,600)):
            for t in np.linspace(a,b,n+1)[1:]:
                trace.append(step(m,d,t,mount))
        for _ in range(481):
            trace.append(step(m,d,seat,mount,True))
        tr = np.asarray(trace)
        held,end,bad = yr.evaluate(tr,cfg,ep)
        contact = np.flatnonzero(np.linalg.norm(tr[:FORK,12:15],axis=1)>.003)
        if tr[tr[:,19]>0,8:12].any():
            raise ValueError("drive after release")
        np.savez_compressed(folder/(action+".npz"),trace=tr)
        rows.append(dict(**c,action=action,prefix=sha256(tr[:FORK].tobytes()).hexdigest(),
                         contact_step=int(contact[0]) if len(contact) else None,prefix_ok=not bad[:FORK].any(),
                         first_ok=not bad[:FORK+400].any(),held=held["constrained"],completed=end["completed"],
                         reason=end["failure"],slip_um=end["slip_m"]*1e6 if end["release_hold_s"] else None,
                         yaw=end["final_yaw_error_rad"],release_s=end["release_hold_s"]))
    return rows


def run():
    with record_run("wrist_replication",CFG) as rec:
        (rec.path/"protocol.md").write_bytes(PROTOCOL.read_bytes())
        cases = list(design(rec.parameters))
        _write_json(rec.path/"design.json",cases)
        for name in ("placement","endpoints"):
            _write_json(rec.path/(name+".json"),config(name))
        rows = []
        with ProcessPoolExecutor(7) as pool:
            for group in pool.map(trial,[(rec.path,c) for c in cases]):
                rows.extend(group)
                save(rec.path/"branches.csv",rows)
        rec.summary.update(starts=len(rows),completed=sum(r["completed"] for r in rows))
    print(rec.path)


if __name__=="__main__":
    run()
