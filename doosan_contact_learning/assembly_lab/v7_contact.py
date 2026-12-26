"""Six-DOF contact direction diagnostic on the native assembly workbench."""
from copy import deepcopy
from hashlib import sha256

import numpy as np
from scipy.spatial.transform import Rotation

from .design import ROOT, demo
from .geometry import profile, rotation
from .physics import Simulation
from .studies import wrench_channels

DIRECTIONS = np.array([[1., 0], [-1., 0], [0, 1.], [0, -1.]])
NAMES = ("+X", "-X", "+Y", "-Y")
DT = .0005
CYCLE = 20
DELAY = 2
WINDOW = 300


def scene(config):
    d = demo("d")
    d.contact_ms = config["tau"]
    for p in d.parts:
        p.friction = config["mu"]
    p = d.parts[-1]
    x, y = DIRECTIONS[NAMES.index(config["direction"])]*config["offset"]
    p.pos = (float(x), float(y), 55.)
    p.angles = (config["roll"], config["pitch"], config["yaw"]+config["yaw_error"])
    p.trajectory = ((1.35, 0, 0, -35.25, 0, 0, 0),)
    if (not 0 <= config["offset"] <= 6 or max(map(abs,p.angles)) > 12
            or max(abs(p.angles[0]),abs(p.angles[1])) > 2 or not 0 <= config["mu"] <= 1
            or not 1 <= d.contact_ms <= 10 or abs(config["yaw"]) > 10):
        raise ValueError("偏移 0–6 mm，倾角 ±2°，视觉偏航 ±10°，总偏航 ±12°，摩擦 0–1，接触常数 1–10 ms")
    return d


def hypotheses(w, height, minimum=3):
    """Only delayed wrench and encoder height. Shift moment to the lower face."""
    loaded = w[w[:, 2] > .2]
    result = {"视觉": np.zeros(2)}
    if len(loaded) < minimum or height < 45:
        return {k: np.zeros(2) for k in ("视觉", "三轴力", "六轴力矩")}
    fx, fy, fz, mx, my, _ = np.median(loaded, axis=0)
    # r x F with r_z = -20 mm. A post supports the side opposite the offset.
    arm = np.array([-my-.020*fx, mx-.020*fy])*1000/fz
    for key, vector, threshold in (("三轴力", [fx,fy], .05), ("六轴力矩", arm, 8.)):
        scores = DIRECTIONS @ vector
        result[key] = (4*DIRECTIONS[scores.argmax()] if scores.max() >= threshold else np.zeros(2))
    return result


def step(sim, steps):
    for _ in range(steps):
        sim.advance()
        if sim.norm > 12 or np.linalg.norm(sim.load.moment) > .5:
            return "load"
    return ""


def readings(sim):
    row = sim.history[-1-DELAY]
    return np.array((*row[10:13], *row[14:17]))


def probe(sim, noise=None):
    servo = sim.drives[3]
    for _ in range(135):
        stop = step(sim, CYCLE)
        if stop:
            return stop
        bias = 0 if noise is None else noise[len(sim.history)-1-DELAY,2]
        if readings(sim)[2]+bias > .35:
            break
    else:
        return "no_trigger"
    pos, orient, _, _ = servo.target(sim.data.time)
    servo.path = [(0, pos, orient, np.zeros(3), np.zeros(3), 1.)]
    servo.ends = np.array([1.])
    sim.solve()
    return step(sim, 5*CYCLE)


def support_min(history, stride):
    # One block of delayed Fz samples per 10 ms decision. No contact labels.
    return min(history[-1-DELAY-j][12] for j in range(0,CYCLE,stride))


def lateral_excess(measured, mu):
    """Necessary friction check only. No contact identity is available."""
    return np.median(np.linalg.norm(measured[:,:2],axis=1)-mu*measured[:,2])


def follow(sim, delta, yaw, stride, noise=None, descent=None, align_flat=False, lateral=False,
           lateral_mu=None):
    servo = sim.drives[3]
    start = sim.data.time
    pos, orient, _, _ = servo.target(start)
    high = sim.design.parts[3].pos[2]*.001
    raised = np.r_[pos[:2], high]
    aligned = raised + np.r_[delta*.001, 0.]
    turn = rotation([0, 0, -yaw]).as_rotvec()
    level = rotation([0, 0, -yaw])*orient
    if align_flat:
        # Only the drive reference is leveled. Keep commanded heading and timing.
        heading = orient.as_euler("xyz",degrees=True)[2]
        level = rotation([0,0,heading-yaw])
        turn = (level*orient.inv()).as_rotvec()
    zero = np.zeros(3)
    servo.path = [(start,pos,orient,raised-pos,zero,.4),
                  (start+.4,raised,orient,aligned-raised,turn,.3)]
    elapsed = .7
    ends = [.4,.7]
    current = aligned
    for duration,dz in descent or [(1.35,round(19.75-high*1000,9))]:
        shift = np.array([0.,0.,dz/1000])
        servo.path.append((start+elapsed,current,level,shift,zero,duration))
        current = current+shift
        elapsed += duration
        ends.append(elapsed)
    servo.ends = start+np.array(ends)
    sim.solve()
    held = 0
    for _ in range(250):
        stop = step(sim, CYCLE)
        if stop:
            return stop
        # Only arrived encoder and force observations can start release.
        row = sim.history[-1-DELAY]
        if noise is None:
            minimum = support_min(sim.history,stride)
        else:
            end = len(sim.history)-1-DELAY
            minimum = min(sim.history[end-j][12]+noise[end-j,2] for j in range(0,CYCLE,stride))
        ready = row[0] >= start+2.05 and abs(row[4]-20)<1 and minimum>.1
        if lateral and ready:
            end = len(sim.history)-1-DELAY
            indexes = np.arange(end-CYCLE+stride,end+1,stride)
            measured = np.array([sim.history[int(k)][10:13] for k in indexes])
            if noise is not None:
                measured += noise[indexes,:3]
            mu = sim.design.parts[3].friction if lateral_mu is None else lateral_mu
            ready = lateral_excess(measured,mu)<=.2
        held = held+1 if ready else 0
        if held >= 16:
            sim.design.parts[3].release_s = sim.data.time
            sim.solve()
            return step(sim, WINDOW)
    return "timeout"


def evaluate(q, floor, release, post_height=30.):
    """Check the entire before/after window, including tilt and actual floor support."""
    if release < WINDOW or len(q)-release-1 != WINDOW:
        return "window"
    end = q[release-WINDOW+1:]
    if np.min(floor[release-WINDOW+1:release+1]) <= .1:
        return "unsupported"
    if np.linalg.norm(end[WINDOW:,:3]-q[release,:3],axis=1).max() > .001:
        return "slip"
    rot = Rotation.from_quat(end[:,[4,5,6,3]]).as_matrix()
    n,b = profile()
    from .geometry import offset
    vertices = np.array([[x,y,z] for x,y in offset(0) for z in (-20.,20.)])
    xyz = vertices @ rot.transpose(0,2,1) + end[:,None,:3]*1000
    if abs(xyz[:,::2,2]).max() > 1:
        return "depth"
    # Conservative full-height envelope with a 0.1 mm reserve on both boundaries.
    if (xyz[:,:,:2] @ n.T - b).max() > 2.9:
        return "rim"
    post = (np.array([[0,0,0],[0,0,post_height]])-end[:,None,:3]*1000) @ rot
    if np.linalg.norm(post[:,:,:2],axis=2).max() > 2.9:
        return "post"
    return "ok"


def run_study(run):
    c = run.config
    run.track(ROOT/"model/model1.stl", ROOT/"configs/d_outer_62x86_v1.json",
              ROOT/"configs/d_fixture_concept_v2.json")
    parent = Simulation(run.design, 3)
    if parent.model.nv != 6 or parent.dt != DT:
        raise ValueError("需要六自由度 D 件及 0.5 ms 步长")
    stop = probe(parent)
    fork = len(parent.history)-1
    samples = np.array([[*r[10:13],*r[14:17]] for r in parent.history])
    obs = samples[fork-DELAY-4*CYCLE:fork-DELAY+1:CYCLE] if not stop else np.empty((0,6))
    choices = hypotheses(obs, parent.history[-1-DELAY][4] if not stop else 0)
    choices["保留首触"] = choices["六轴力矩"]
    if not stop and (obs[:,2]>.2).sum() < 3:
        trigger = fork-DELAY-5*CYCLE
        first = samples[trigger:trigger+1]
        if first[0,2] > .35:
            choices["保留首触"] = hypotheses(first,parent.history[trigger][4],minimum=1)["六轴力矩"]
    run.extra.update(fork=fork, sample_ms=(fork-DELAY)*.5, observations=obs,
                     mass_kg=float(parent.model.body_mass[parent.ids[3]]))
    stride = 2 if c["gate"]=="1 ms" else CYCLE
    for name, delta in choices.items():
        run.start(name, len(choices))
        sim = deepcopy(parent)
        reason = stop or follow(sim,delta,c["yaw"],stride)
        record(run,sim,name,delta,reason,stop,fork,obs,stride)


def record(run,sim,name,delta,reason,stop,fork,obs,stride,noise=None,extra=None):
    rows = list(sim.history)
    raw = np.array([r[:1]+r[2:-1] for r in rows])
    q = raw[:,1:8].copy()
    q[:,:3] *= .001
    w = raw[:,[9,10,11,13,14,15]]
    floor = np.array([r[-1].get(0,(0,0,0,0))[2] for r in rows])
    release = round(sim.design.parts[3].release_s/DT)
    if not reason:
        reason = evaluate(q,floor,release,sim.design.parts[2].size[1])
    ix = np.arange(len(rows))//CYCLE*CYCLE-DELAY
    measured = w if noise is None else w+noise[:len(w)]
    seen = measured[ix.clip(0)].copy()
    seen[ix<0] = np.nan
    ch = wrench_channels(w, seen)
    block = np.full(len(rows),np.nan)
    for tick in range(CYCLE*2,len(rows),CYCLE):
        end = tick-DELAY
        block[tick:tick+CYCLE] = measured[end-CYCLE+stride:end+1:stride,2].min()
    ch["gate_min_N"] = block
    ch.update(zip(("x_mm","y_mm","z_mm"),raw[:,1:4].T))
    ch.update(zip(("roll_deg","pitch_deg","yaw_deg"),
                  Rotation.from_quat(q[:,[4,5,6,3]]).as_euler("xyz",degrees=True).T))
    ch.update(floor_N=floor, released=(np.arange(len(q))>release).astype(float) if release else np.zeros(len(q)))
    if run.key=="height":
        residual = np.full(len(rows),np.nan)
        for tick in range(CYCLE*2,len(rows),CYCLE):
            end = tick-DELAY
            residual[tick:tick+CYCLE] = lateral_excess(
                measured[end-CYCLE+stride:end+1:stride],sim.design.parts[3].friction)
        ch["lateral_excess_N"] = residual
        for body,label in ((1,"rim"),(2,"post")):
            ch[label+"_normal_N"] = np.array([r[-1].get(body,(0,0,0,0))[3] for r in rows])
    events = [[fork*.5,"分支" if not stop else stop]]
    if not stop:
        events.insert(0,[(fork-5*CYCLE)*.5,"探触触发"])
    if release:
        events.append([release*.5,"释放"])
    metrics = dict(reason=reason, dx=float(delta[0]), dy=float(delta[1]),
                   loaded=int((obs[:,2]>.2).sum()), peak_n=sim.peak,
                   final_z_mm=float(raw[-1,3]), ms=float(raw[-1,0]*1000),
                   release_index=release, prefix=sha256(raw[:fork+1].tobytes()).hexdigest())
    metrics.update(extra or {})
    run.record(name,metrics,raw[:,0],ch,qpos=q,model=dict(kind="sixd"),events=events,raw=raw)
