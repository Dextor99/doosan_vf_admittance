"""Second decision on a guided D-part in rim contact."""
from concurrent.futures import ProcessPoolExecutor
from hashlib import sha256
import numpy as np
import mujoco as mj
from contact_sim import yaw_release as yr
from contact_sim.placement import walls,outline
from .route_b_fork import config,design,save_trace
from .info_peg import CFG,PROTOCOL
from .records import record_run,_write_json
from .peg_dual import save


def room(cfg,xy,yaw):
    poly = outline(cfg)
    n,_,h = walls(poly)
    c,s = np.cos(yaw),np.sin(yaw)
    pts = poly@np.array([[c,s],[-s,c]])+xy
    return min(h+.00015-(n@pts.T).max(axis=1))


def choice(q):
    return min(("maintain","plus","minus"),key=lambda a:abs(q+{"minus":-.03,"plus":.03,"maintain":0.}[a]))


def batch(job):
    c,root = job
    path = root/c["name"]
    path.mkdir()
    cfg,ep = config("placement"),config("endpoints")["placement"]
    m = yr.model(cfg,.15+.05*c["rep"])
    d = mj.MjData(m)
    start = np.array([(.000095,.000025)[c["level"]],0.,.00025,c["value"]])
    d.qpos[:] = start
    grip = start.copy()
    grip[3] += c["sign"]*.006
    prefix = []
    for i in range(580):
        grip[2] = .00025-min(.000265,max(i-80,0)*.000000625)
        prefix.append(yr.drive(m,d,cfg,grip))
    snapshot = yr.snapshot(m,d)
    raw = np.array(prefix)
    sample = raw[564]
    rng = np.random.default_rng(c["seed"]+500)
    yaw = sample[3]+rng.normal(0,.0005)
    xy = sample[:2]+rng.normal(0,.000002,2)
    w = raw[516:580:8,12:18]+rng.normal(0,[.001]*3+[1e-6]*3,(8,6))
    contact = np.flatnonzero(np.linalg.norm(raw[:,12:15],axis=1)>.003)
    if not len(contact) or contact[0]>=572:
        raise ValueError("no contact before decision")
    view = dict(yaw=yaw,xy=xy.tolist(),grip=grip.tolist(),relative=yaw-grip[3],margin=room(cfg,xy,yaw),
                wrench=w.tolist(),vision_step=564,sample_steps=list(range(516,580,8)))
    _write_json(path/"visible.json",view)
    rows = []
    for retreat in (False,True):
        for action,delta in (("maintain",0.),("plus",.03),("minus",-.03)):
            d = yr.restore(m,snapshot)
            seq = prefix.copy()
            neutral = grip.copy()
            if retreat:
                neutral[2] = .00015
            orient = neutral.copy()
            orient[0] = 0.
            orient[3] += delta
            seat = orient.copy()
            seat[2] = -.003
            for a,b,n in ((grip,neutral,80),(neutral,orient,320),(orient,seat,1400),(seat,seat,600)):
                for target in np.linspace(a,b,n+1)[1:]:
                    seq.append(yr.drive(m,d,cfg,target))
            for _ in range(481):
                seq.append(yr.drive(m,d,cfg,seat,True))
            tr = np.asarray(seq)
            held,end,bad = yr.evaluate(tr,cfg,ep)
            rows.append(save_trace(path,f"{action}_{int(retreat)}",tr,580,400,not bad[:980].any(),
                max(0.,-min(tr[:980,2]))/ep["seat_m"],end["completed"],end["failure"],
                name=c["name"],rep=c["rep"],retreat=retreat,move=action,contact_step=int(contact[0]),
                prefix_ok=not bad[:580].any(),margin_um=view["margin"]*1e6,
                relative_mrad=view["relative"]*1e3,actual_relative_mrad=(sample[3]-grip[3])*1e3,
                vision=choice(yaw),occluded=choice(grip[3]),held=held["constrained"],
                end_yaw=end["final_yaw_error_rad"],release_s=end["release_hold_s"]))
    if len({r["prefix"] for r in rows})!=1:
        raise ValueError("prefix changed")
    return rows


def run():
    with record_run("info_slot",CFG) as rec:
        (rec.path/"protocol.md").write_bytes(PROTOCOL.read_bytes())
        jobs = [(c,rec.path) for c in design(config("route_b_fork")) if c["task"]=="I"]
        with ProcessPoolExecutor(6) as pool:
            rows = [r for group in pool.map(batch,jobs) for r in group]
        save(rec.path/"branches.csv",rows)
        rec.summary.update(starts=len(rows),completed=sum(r["completed"] for r in rows))
    print(rec.path)


if __name__=="__main__":
    run()
