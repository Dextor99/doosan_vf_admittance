"""Separate mechanism checks for yaw recovery and lateral surface observability."""
from concurrent.futures import ProcessPoolExecutor
from math import pi,cos,sin
from hashlib import sha256
import numpy as np
import mujoco as mj
from contact_sim.paired_v54 import build,noise,wrench,SIGN,snapshot,restore,direction
from contact_sim.placement import outline
from .peg_factorial import CFG,ROOT,record_run,save

PROTOCOL = ROOT/"docs/reviews/20261223_cross_protocol.md"


def cameras(seed,block,angle):
    """Independent re-view noise on the same mount. Angles in degrees, times in ms."""
    rng = np.random.default_rng([seed,block,88])
    persistent = rng.choice([-1.,1.])*2
    return [dict(sample_ms=t,arrival_ms=t+60,angle=angle+persistent+rng.normal(0,2),
                 visible=(i>0 and block%4!=3))
            for i,t in enumerate((0,1120))]


def visual_action(frames,now):
    usable = [r for r in frames if r["visible"] and r["arrival_ms"]<=now]
    if not usable:
        return 0
    angle = usable[-1]["angle"]
    return 0 if abs(angle)<3 else int(-6*np.sign(angle))


VIEWS = ('hidden','visible','recovered')


def observations(seed,block,angle,tr):
    rng = np.random.default_rng([seed,block,88])
    bias = rng.choice([-1.,1.])*2
    rng.normal(0,2)  # Original hidden frame at t=0.
    return {f'angle_{i}':angle+tr[i,3]*180/pi+bias+rng.normal(0,2) for i in (1120,1130)}


def decision(row,view,now=1200):
    if view not in VIEWS:
        raise ValueError(view)
    frames = [dict(arrival_ms=i+60,visible=view==condition,angle=float(row[f'angle_{i}']))
              for i,condition in [(1120,'visible'),(1130,'recovered')]
              if view==condition and i+60<=now]
    return visual_action(frames,now)


def yaw_step(m,d,ctl,spec,cmd,free):
    q = d.qpos.copy()
    d.qfrc_applied[:3] = ctl["stiffness_n_m"]*(cmd[:3]*.001-q[:3])-ctl["damping_ns_m"]*d.qvel[:3]
    d.qfrc_applied[2] += spec["mass_kg"]*9.81
    d.qfrc_applied[3] = .22*(cmd[3]-q[3])-.006*d.qvel[3]
    if free:
        d.qfrc_applied[:] = 0
    mj.mj_step(m,d)
    if d.warning.number.any():
        raise ValueError("integrator")
    w,pen = wrench(m,d,q[:3])
    w[:3] *= SIGN
    w[3:] *= SIGN
    return q,w,pen


def yaw_trial(job, *, joint=False, recovery=None):
    cfg,b,angle,mu,folder = job
    key = f"I_{b}_{angle}_{mu}"
    case = dict(task="I",camera_mm=3,block=b,profile="base",yaw=angle*pi/180,mu=mu,
                chamfer_mm=0,error_x=3*cos(b*pi/4),error_y=3*sin(b*pi/4))
    spec = dict(cfg["I"],yaw_joint=True)
    m,center,normals,_ = build(spec,case,.001)
    d = mj.MjData(m)
    d.qpos[2] = .006
    ctl = cfg["controller"]
    random = noise(cfg,case)
    t = np.zeros((3200,19))
    i = 0
    stopped = False

    def advance(cmd,free=False):
        nonlocal i,stopped
        q,w,pen = yaw_step(m,d,ctl,spec,cmd,free)
        t[i,:4],t[i,4:8],t[i,8:14] = q,cmd,w
        t[i,14:] = pen,free,*d.qfrc_applied[:3]
        i += 1
        stopped = np.linalg.norm(w[:3])>ctl["max_n"] or np.linalg.norm(w[3:])>ctl["max_nm"]

    start = np.array([0.,0.,6.,0.])
    for k in range(620):
        cmd = start.copy()
        cmd[2] = max(-2.,6.-max(0,k-119)*.02)
        advance(cmd)
        if stopped:
            raise ValueError("early load")
    frames = t[:610:5,8:14]+random[:122]
    frames -= frames[:20].mean(axis=0)
    axis = direction(frames,"history")
    mz = frames[-4:,5].mean()
    for cmd in np.linspace(cmd,start,401)[1:]:
        advance(cmd)
        if stopped:
            raise ValueError("retreat load")
    for _ in range(180):
        advance(start)
        if stopped:
            raise ValueError("re-view load")
    snap = snapshot(m,d)
    view = cameras(cfg["seed"],b,angle+t[1120,3]*180/pi)
    visual = visual_action(view,i)
    torque = 0 if abs(mz)<.006 else int(6*np.sign(mz))
    prefix = sha256(t[:i].tobytes()).hexdigest()
    poly = outline(dict(spec,arc_segments=24,radius_m=spec["radius_mm"]*.001))*1000
    bound = (poly@normals.T).max(axis=0)+spec["clearance_mm"]
    rows = []
    if joint or recovery:
        views = observations(cfg["seed"],b,angle,t)
    if recovery:
        menu = recovery(cfg,case,axis,views,t,center)
    else:
        menu = [(mm,turn,mm*axis,0,None) for mm in ((0,2,4) if joint else (2,)) for turn in (0,-6,6)]
    for mm,turn,xy,shift,metadata in menu:
        d = restore(m,snap)
        i,stopped = 1200,False
        target = np.array([*xy,6.,turn*pi/180])
        target[0] += shift
        seat = target.copy()
        seat[2] = -11.
        for cmd in np.vstack((np.linspace(start,target,201)[1:],np.linspace(target,seat,851)[1:],np.tile(seat,(150,1)))):
            advance(cmd)
            if stopped:
                break
        released = not stopped and t[i-1,2]<=-.009
        if released:
            for _ in range(150):
                advance(seat,True)
                if stopped:
                    break
        tr = t[:i].copy()
        file = f"{key}_{mm}_{turn}.npz" if joint else f"{key}_{turn}.npz"
        if recovery:
            file = f"{key}_{shift}_{metadata['policy']}.npz"
        np.savez_compressed(folder/file,trace=tr)
        rot = case["yaw"]+tr[:,3]
        co,si = np.cos(rot),np.sin(rot)
        matrices = np.stack([co,si,-si,co],axis=1).reshape(-1,2,2)
        pos = tr[:,:2]*1000-center
        excess = ((poly@matrices@normals.T).max(axis=1)+pos@normals.T-bound).max(axis=1)
        legal = not ((tr[:,2]<-.001)&(excess>1)).any()
        good = (tr[:,2]<=-.009)&(np.linalg.norm(pos,axis=1)<=2)&(excess<=1)
        held = released and good[2250:2400].all()
        stable = released and len(tr)==2550 and good[-150:].all()
        f = np.linalg.norm(tr[:,8:11],axis=1)
        rows.append(dict(parent=key,block=b,yaw_deg=angle,mu=mu,prefix=prefix,turn=turn,
                         dx=xy[0],dy=xy[1],mz=mz,visible=view[-1]["visible"],
                         angle_obs=view[-1]["angle"] if view[-1]["visible"] else None,
                         sample_ms=1120,arrival_ms=1180,decision_ms=1200,
                         visual=visual,torque=torque,final_deg=rot[-1]*180/pi,
                         legal=legal,held=held,stable=stable,load=stopped,time_s=i*.001,
                         peak_n=f.max(),impulse_ns=f.sum()*.001,
                         completed=bool(not stopped and legal and held and stable)))
        if joint or recovery:
            rows[-1].update(mm=mm,seed=cfg['seed'],digest=sha256(tr.tobytes()).hexdigest(),**views)
        if recovery:
            rows[-1].update(shift=shift,**metadata)
    return rows


def run():
    with record_run("cross_yaw",CFG) as rec:
        (rec.path/"protocol.md").write_bytes(PROTOCOL.read_bytes())
        jobs = [(rec.parameters,b,a,mu,rec.path) for b in range(8)
                for a in (-6,0,6) for mu in rec.parameters["friction"]]
        with ProcessPoolExecutor(8) as pool:
            rows = [r for group in pool.map(yaw_trial,jobs) for r in group]
        save(rec.path/"yaw.csv",rows)
        rec.summary.update(rows=len(rows))
    print(rec.path)


if __name__=="__main__":
    run()
