"""Guided part with a persistent unobserved tool-to-part mounting offset."""
from itertools import product
from concurrent.futures import ProcessPoolExecutor
import numpy as np
import mujoco as mj
from .info_slot import choice,room
from .info_peg import CFG
from .route_b_fork import yr,config,save_trace
from .records import ROOT,record_run,_write_json
from .peg_dual import save


def sign_action(signal,threshold):
    return "plus" if signal>threshold else "minus" if signal < -threshold else "maintain"


def hidden(v):
    w = np.array(v["wrench"])
    if w.shape!=(8,6) or not np.isfinite(w).all():
        raise ValueError("invalid history")
    current = sign_action(w[-1,1],.003)
    history = sign_action(w[:,1].mean(),.003)
    def fallback(mx):
        return history if history!="maintain" else sign_action(mx,1e-5)
    return dict(base=choice(v["tool_yaw"]),current=current,history=history,
                moment=fallback(w[-4:,3].mean()),last_moment=fallback(w[-1,3]),
                rounded=fallback(np.round(w[-4:,3],4).mean()),mx_uNm=w[-4:,3].mean()*1e6)


def trial(job):
    root,level,sign,rep = job
    name = f"mount_{level}_{sign}_{rep}"
    folder = root/name
    folder.mkdir()
    cfg = config("placement")
    offset,mu,x = ((.034,.12,40e-6),(.034,.23,40e-6),(.04,.12,40e-6),
                   (.04,.23,40e-6),(.039,.18,35e-6))[level]
    offset *= sign
    m = yr.model(cfg,mu)
    d = mj.MjData(m)
    grip = np.array([x,0.,.00025,0.])
    mount = np.array([0.,0.,0.,offset])
    d.qpos[:] = grip+mount
    prefix = []
    for i in range(580):
        grip[2] = .00025-min(.000265,max(i-80,0)*.000000625)
        prefix.append(yr.drive(m,d,cfg,grip+mount))
    state = yr.snapshot(m,d)
    raw = np.array(prefix)
    rng = np.random.default_rng(938100+2*level+rep)
    w = raw[516:580:8,12:18]+rng.normal(0,[.001]*3+[1e-6]*3,(8,6))
    v = dict(tool_yaw=grip[3],command=grip.tolist(),wrench=w.tolist(),sample_steps=list(range(516,580,8)))
    _write_json(folder/"occluded.json",v)
    yaw = raw[564,3]+rng.normal(0,.0005)
    xy = raw[564,:2]+rng.normal(0,2e-6,2)
    _write_json(folder/"vision.json",dict(yaw=yaw,xy=xy.tolist(),margin=room(cfg,xy,yaw),step=564))
    decisions = hidden(v)
    result = []
    for action,delta in (("maintain",0.),("plus",.03),("minus",-.03)):
        d = yr.restore(m,state)
        path = prefix.copy()
        up = grip.copy()
        up[2] = .00015
        rotated = np.array([0.,0.,.00015,delta])
        seat = rotated.copy()
        seat[2] = -.003
        for a,b,n in ((grip,up,80),(up,rotated,320),(rotated,seat,1400),(seat,seat,600)):
            for target in np.linspace(a,b,n+1)[1:]:
                path.append(yr.drive(m,d,cfg,target+mount))
        for _ in range(481):
            path.append(yr.drive(m,d,cfg,seat,True))
        tr = np.asarray(path)
        held,end,bad = yr.evaluate(tr,cfg,config("endpoints")["placement"])
        result.append(save_trace(folder,action,tr,580,400,not bad[:980].any(),
            max(0.,-min(tr[:980,2]))/.003,end["completed"],end["failure"],name=name,level=level,rep=rep,
            offset=offset,mu=mu,x=x,vision=choice(yaw),prefix_ok=not bad[:580].any(),
            peak_contact_n=np.linalg.norm(raw[:,12:15],axis=1).max(),held=held["constrained"],
            release_s=end["release_hold_s"],**decisions))
    if len({r["prefix"] for r in result})!=1:
        raise ValueError("inconsistent prefix")
    return result


def run():
    with record_run("info_offset",CFG) as rec:
        (rec.path/"protocol.md").write_bytes((ROOT/"docs/reviews/20261223_info_offset_protocol.md").read_bytes())
        jobs = [(rec.path,*p) for p in product(range(5),(-1,1),range(2))]
        with ProcessPoolExecutor(8) as pool:
            rows = [r for group in pool.map(trial,jobs) for r in group]
        save(rec.path/"branches.csv",rows)
        rec.summary.update(starts=len(rows),completed=sum(r["completed"] for r in rows))
    print(rec.path)


if __name__=="__main__":
    run()
