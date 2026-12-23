"""Equal-duration passive and active sensing before guided placement."""
from concurrent.futures import ProcessPoolExecutor
from hashlib import sha256
import mujoco as mj
import numpy as np
from .wrist_replication import ROOT, FORK, MENU, config, design, plant, step, yr, save
from .records import record_run, _write_json

CFG = ROOT/"configs/active_probe.json"
PROTOCOL = ROOT/"docs/reviews/20261223_active_probe_protocol.md"
DECIDE = FORK+240
RELEASE = DECIDE+2400
PATHS = ("wait","probe")


def motion(target, path, *, probe_x=40e-6):
    if path=="wait":
        return [(target,240)]
    if path!="probe":
        raise ValueError(path)
    up = target.copy()
    up[2] = 40e-6
    across = np.array([probe_x,0,40e-6,target[3]])
    down = across.copy()
    down[2] = -15e-6
    return [(up,48),(across,48),(down,80),(down,64)]


def metrics(t,cfg,ep,*,decision=DECIDE,clearance_m=.00015,extra=False):
    release = decision+2400
    if t.shape!=(release+481,38) or not np.isfinite(t).all():
        raise ValueError("trace")
    np.testing.assert_array_equal(t[:,19],np.arange(len(t))>=release)
    if t[release:,8:12].any():
        raise ValueError("late drive")
    _,end,bad = yr.evaluate(t,cfg,ep,clearance_m=clearance_m)
    force = np.linalg.norm(t[:,12:15],axis=1)
    moment = np.linalg.norm(t[:,15:18],axis=1)
    result = dict(completed=bool(end["completed"]),reason=end["failure"],
                prefix_bad=bool(bad[:FORK].any()),sense_bad=bool(bad[FORK:decision].any()),
                violation=bool(bad.any()),overload=bool((force>cfg["max_force_n"]).any()
                    or (moment>cfg["max_moment_nm"]).any()),
                contact=bool((force[FORK:decision]>.003).any()),
                peak_n=force.max(),peak_nm=moment.max(),
                impulse_ns=force[:-1].sum()*cfg["dt_s"],
                sense_ns=force[FORK:decision].sum()*cfg["dt_s"],
                prefix=sha256(t[:FORK].tobytes()).hexdigest(),
                decision=sha256(t[:decision].tobytes()).hexdigest())


    if extra:
        stop = int(np.argmax(bad)) if bad.any() else len(t)-1
        result.update(time_ms=(len(t)-1)*.25,first_bad=stop if bad.any() else -1,
                      until_ns=force[:min(stop+1,len(t)-1)].sum()*cfg["dt_s"])
    return result


def trial(args,*,paths=PATHS,extended=False,probe_x=40e-6):
    root,c = args
    folder = root/c["parent"]
    folder.mkdir()
    cfg,ep = config("placement"),config("endpoints")["placement"]
    m,source = plant(cfg,c)
    (folder/"plant.xml").write_text(source)
    d = mj.MjData(m)
    mount = np.array([0.,0.,0.,c["offset"]])
    dx = c.get("slot_error",0.)
    target = np.array([c["x"]+dx,c["y"],.00025,c["tool_yaw"]])
    d.qpos[:] = np.r_[target+mount,target]
    prefix = []
    for i in range(FORK):
        target[2] = .00025-min(.000265,max(i-80,0)*.000000625)
        target[1] = c["y"]+max(0,i-460)*c["shear"]/120
        prefix.append(step(m,d,target,mount))

    def advance(state,trace,start,segments):
        for stop,n in segments:
            for cmd in np.linspace(start,stop,n+1)[1:]:
                trace.append(step(m,state,cmd,mount))
            start = stop
        return start

    snap = yr.snapshot(m,d)
    rows = []
    for label in paths:
        path = "probe" if isinstance(label,int) else label
        amplitude = label*1e-6 if isinstance(label,int) else probe_x
        state = yr.restore(m,snap)
        history = prefix.copy()
        segments = [] if path=="early" else motion(target,path,probe_x=amplitude)
        if path=="probe" and dx:
            # Last three targets are specified in the estimated slot frame.
            segments = segments[:1]+[(q+np.array([dx,0,0,0]),n) for q,n in segments[1:]]
        last = advance(state,history,target,segments)
        branch = yr.snapshot(m,state)
        for action,delta in zip(MENU,(0.,.03,-.03)):
            state = yr.restore(m,branch)
            trace = history.copy()
            up = last.copy()
            up[2] = .00015
            rotate = np.array([dx,0.,.00015,c["tool_yaw"]+delta])
            seat = rotate.copy()
            seat[2] = -.003
            advance(state,trace,last,[(up,80),(rotate,320),(seat,1400),(seat,600)])
            for _ in range(481):
                trace.append(step(m,state,seat,mount,True))
            t = np.asarray(trace)
            rows.append(dict(**c,path=str(label),action=action,**metrics(
                t,cfg,ep,decision=len(history),clearance_m=c.get("clearance_m",.00015),extra=extended)))
            np.savez_compressed(folder/f"{label}_{action}.npz",trace=t)
    return rows


def run():
    with record_run("active_probe",CFG) as rec:
        (rec.path/"protocol.md").write_bytes(PROTOCOL.read_bytes())
        cases = list(design(rec.parameters))
        _write_json(rec.path/"design.json",cases)
        for name in ("placement","endpoints"):
            _write_json(rec.path/(name+".json"),config(name))
        rows = []
        with ProcessPoolExecutor(8) as pool:
            for group in pool.map(trial,[(rec.path,c) for c in cases]):
                rows.extend(group)
                save(rec.path/"branches.csv",rows)
        rec.summary.update(starts=len(rows),completed=sum(r["completed"] for r in rows))
    print(rec.path)


if __name__=="__main__":
    run()
