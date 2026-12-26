"""Paired offline V2 branches. Same probe and exogenous inputs, independent dynamics."""
import copy
import csv
import hashlib
from policy.v70_b4r import choose
from contact_sim.observation_queue import Frame
from concurrent.futures import ProcessPoolExecutor
import numpy as np
from contact_sim.v70_fixture import build, P,N,W,BN,BB,POST,rot
from policy.v70_menu import rank,GRID
from .v70_active import Plant,OUT,SCALE

LIMIT = 600


def score(raw,stop):
    free = np.flatnonzero(raw[:,14])
    release = int(free[0]) if len(free) else None
    loads = np.linalg.norm(raw[:,8:11],axis=1)
    hits = np.flatnonzero(loads>.2)
    peak = float(loads.max())
    reason = stop
    slip = None
    margin = None
    if not reason:
        if release is None or release<150 or len(raw)-release!=150 or not raw[release:,14].all():
            reason = 'window'
        else:
            q = raw[release-150:,:4]
            slip = float(np.linalg.norm(q[150:,:3]-q[149,:3],axis=1).max())
            margin = float(min(min(np.min(W-((P@rot(a).T+[x,y])@N.T)),
                                   np.min(BB-((POST-[x,y])@rot(a)@BN.T)))
                               for x,y,z,a in q))
            if peak>12 or np.linalg.norm(raw[:,11:14],axis=1).max()>.5:
                reason='load'
            elif len(raw)>LIMIT*10:
                reason='deadline'
            elif np.max(abs(q[:,2]))>1 or margin<0 or slip>1:
                reason='seat'
            elif not np.all(raw[release-150:release,10]>.1):
                reason='unsupported'
    return dict(reason=reason or 'ok',release=release,ms=len(raw),peak=peak,slip=slip,
                margin=margin,contact=int(hits[0]) if len(hits) else None)


def branch(world,origin,goal,periodic=None):
    # Relative encoder targets. Convert only at plant boundary.
    if goal is None:
        return 'no_candidate'
    phase = 'lift'
    dwell = settled = 0
    first = True
    for _ in range(len(world.raw)//10,LIMIT):
        if world.stop:
            return world.stop
        p = world.pose-origin
        w = world.w
        if phase=='lift' and p[2]>=33:
            phase='align'
        if phase=='align' and np.max(abs((goal-p[[0,1,3]])*[1,1,25]))<.1:
            phase='insert'
        target = np.r_[goal[:2],34.,goal[2]]
        if phase=='lift' and not first:
            target[[0,1,3]]=p[[0,1,3]]
        if phase=='insert':
            target[2]=-1
        first = False
        dz = .08 if p[2]<2 and phase=='insert' else .65
        bound = np.array([.45,.45,dz,.015])
        cmd = p+np.clip(target-p,-bound,bound)
        if phase=='align' and periodic is not None:
            now = len(world.raw)
            scale = np.array([1,1,1,.1])
            model,sample = periodic
            frames = [Frame('vision',0,sample,sample+20,tuple(map(float,goal/[1,1,.1])),'C'),
                      Frame('wrench',0,now-1,now,tuple(map(float,w/SCALE)),'C')]
            action = choose(frames,now_ms=now,deadline_ms=LIMIT*10,
                            max_age_ms=dict(vision=LIMIT*10,wrench=10,tracking=10),model=model,
                            pose=p/scale,target_z=34,force_target=np.zeros(6),
                            lower=-bound/scale,upper=bound/scale,vision_weight=1.)
            if action.increment is None:
                return action.status
            cmd = p+scale*action.increment
        if phase=='insert' and abs(p[2])<=.2:
            cmd[2] = max(-.55,p[2]-.55)
            settled += 1
            dwell = dwell+1 if settled>5 and w[2]>.15 else 0
        else:
            settled = dwell = 0
        if dwell>=16:
            if len(world.raw)+150>LIMIT*10:
                return 'deadline'
            for _ in range(15):
                world.cycle(cmd+origin,True)
                if world.stop:
                    return world.stop
            return ''
        world.cycle(cmd+origin)
    return world.stop or 'deadline'


def trial(job):
    idx,mm,sign,stress,side = job
    m = build()
    seed = 72000+idx
    origin = np.array([side*mm,0.,0.,np.radians(5*sign)])
    world = Plant(m,origin+[0,0,34,0],seed,stress)
    # A common vertical probe stops on an arrived load or near the seat.
    for _ in range(180):
        p = world.pose-origin
        if world.stop or world.w[2]>.35 or p[2]<1:
            break
        cmd = p.copy()
        cmd[2] -= .6
        world.cycle(cmd+origin)
    if world.stop:
        raise ValueError((job,world.stop))
    fork = len(world.raw)
    # Synthetic stationary camera in encoder frame. Initial reading was zero;
    # new frames have a bounded residual independent of command choice.
    sample = (fork-20)//50*50
    rng = np.random.default_rng(seed+sample)
    bias = np.array([rng.choice([-1.,1.]),0.,np.radians(rng.choice([-2.,2.]))])
    estimate = origin[[0,1,3]]+bias
    with np.load(OUT/'active.npz') as archive:
        g = archive['model']
    choices,cost,nominal,worst = rank(p,world.w,estimate,g,SCALE)
    choices['last'] = rank(p,world.w,np.zeros(3),g,SCALE)[0]['A']
    choices["R"] = choices["visual"]
    traces,rows = {},[]
    for method,j in choices.items():
        other = copy.copy(world)
        other.d = copy.copy(world.d)
        other.raw = world.raw.copy()
        other.rng = copy.deepcopy(world.rng)
        stop = branch(other,origin,None if j is None else GRID[j],(g,sample) if method=="R" else None)
        raw = np.asarray(other.raw)
        digest = hashlib.sha256(raw.tobytes()).hexdigest()
        traces[digest] = raw
        outcome = score(raw,stop)
        rows.append(dict(parent=idx,mm=mm,side=side,sign=sign,stress=stress,method=method,
                         fork=fork,sample=sample,arrival=sample+20,fz=world.w[2],
                         goal=j,cost=None if j is None else cost[j],
                         nominal=None if j is None else nominal[j],worst=None if j is None else worst[j],
                         stop=stop,digest=digest,**outcome))
    np.savez_compressed(OUT/f'p{idx}.npz',origin=origin,estimate=estimate,observed_w=world.w,
                        costs=cost,nominal=nominal,worst=worst,**traces)
    return rows


if __name__=='__main__':
    jobs = [(i,*x) for i,x in enumerate((mm,s,b) for b in (False,True)
                                        for mm in (0,1,3,5) for s in (-1,1))]
    jobs = [(*job,job[2]) for job in jobs]+[(i+16,mm,s,b,-s) for i,mm,s,b in jobs if mm]
    with ProcessPoolExecutor(6) as pool:
        rows = [r for group in pool.map(trial,jobs) for r in group]
    with (OUT/'pairs.csv').open('w') as f:
        writer=csv.DictWriter(f,fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
