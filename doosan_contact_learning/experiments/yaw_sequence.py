"""Two-stage D-slot recovery with causal observations and a shared simulation deadline."""
from concurrent.futures import ProcessPoolExecutor
from hashlib import sha256
from itertools import product
from math import pi,cos,sin
import numpy as np
import mujoco as mj

from .cross_v54 import CFG,ROOT,record_run,save,build,noise,snapshot,restore,yaw_step

PROTOCOL = ROOT/'docs/reviews/20261223_sequence_protocol.md'
SEEDS = (540621,540622)
VIEWS = ('none','xy','yaw','both')
COSTS = (60,240)
POLICIES = ('once','look','retry','exit')
LIMIT = 3800
START = np.array([0.,0.,6.,0.])


def design(cfg):
    for seed,b,angle,mu in product(SEEDS,range(8),(-6,0,6),cfg['friction']):
        a = (b+.5)*pi/4
        yield dict(seed=seed,block=b,yaw_deg=angle,mu=mu,error_x=3*cos(a),error_y=3*sin(a),
                   task='I',camera_mm=3,profile='base',yaw=angle*pi/180,chamfer_mm=0)


def identity(c,shift):
    return f"{c['seed']}_{c['block']}_{c['yaw_deg']}_{c['mu']}_{shift}"


def errors(c):
    rng = np.random.default_rng([c['seed'],c['block'],c['yaw_deg']+6,round(c['mu']*100)])
    bias = rng.choice([-2.,2.])
    return rng.normal(size=(2,3))*[1,1,2]+[0,0,bias]


def observe(row,c,error):
    return np.array([row[0]*1000+c['error_x'],row[1]*1000+c['error_y'],
                     np.degrees(row[3])+c['yaw_deg']])+error


def decide(obs,view,arrival,now,first=False):
    """Only arrived, visible values can affect the incremental command."""
    if arrival>now or view not in VIEWS:
        raise ValueError('unavailable observation')
    delta = np.zeros(4)
    if view in ('xy','both'):
        xy = np.asarray(obs[:2])
        norm = np.linalg.norm(xy)
        if norm and (first or norm>=2):
            delta[:2] = -2*xy/norm
    if view in ('yaw','both') and abs(obs[2])>=3:
        delta[3] = -np.sign(obs[2])*pi/30
    if not np.isfinite(delta).all():
        raise ValueError('invalid command')
    return delta


def probe_fz(tr,err):
    # At t=1800 ms, arrivals 1780..1795 correspond to samples 1770..1785.
    zero = (tr[:100:5,10]+err[:20,2]).mean()
    return float((tr[1770:1790:5,10]+err[354:358,2]-zero).mean())


def score(tr,c,end,stop):
    """D-slot half-space test, only for frames below the top surface."""
    active = np.flatnonzero(tr[:,2]<-.001)
    good = np.zeros(len(tr),dtype=bool)
    legal = True
    if len(active):
        a = np.linspace(pi/3,5*pi/3,25)
        poly = 25*np.column_stack((np.cos(a),np.sin(a)))
        edges = np.roll(poly,-1,axis=0)-poly
        normals = np.column_stack((edges[:,1],-edges[:,0]))
        normals /= np.linalg.norm(normals,axis=1)[:,None]
        bound = (poly@normals.T).max(axis=0)+2
        rot = tr[active,3]+c['yaw']
        co,si = np.cos(rot),np.sin(rot)
        matrices = np.stack([co,si,-si,co],axis=1).reshape(-1,2,2)
        pos = tr[active,:2]*1000+[c['error_x'],c['error_y']]
        excess = ((poly@matrices@normals.T).max(axis=1)+pos@normals.T-bound).max(axis=1)
        legal = bool((excess<=1).all())
        good[active] = (tr[active,2]<=-.009)&(np.linalg.norm(pos,axis=1)<=2)&(excess<=1)
    held = bool(end and len(tr)>=end+150 and good[end:end+150].all())
    stable = bool(end and len(tr)==end+300 and tr[-150:,15].all() and good[-150:].all())
    reason = stop or ('geometry' if not legal else 'unseated' if not held else
                      'unstable' if not stable else 'ok')
    force = np.linalg.norm(tr[:,8:11],axis=1)
    return dict(reason=reason,legal=legal,held=held,stable=stable,
                peak_n=force.max(),impulse_ns=force.sum()*.001,time_ms=len(tr),end_ms=end)


class World:
    def __init__(self,cfg,c):
        self.c = c
        self.spec = dict(cfg['I'],yaw_joint=True)
        self.ctl = cfg['controller']
        self.m = build(self.spec,c,.001)[0]
        self.d = mj.MjData(self.m)
        self.d.qpos[2] = .006
        self.tr = np.zeros((LIMIT,19))
        self.i,self.stop = 0,''
        self.cmd = START.copy()
        self.err = noise(dict(cfg,seed=c['seed']),c)
        self.cam = errors(c)
        self.hold(120)
        self.move_z(-2,400)
        self.hold(100)
        self.move_z(6,400)
        self.hold(180)
        self.first = decide(observe(self.tr[1120],c,self.cam[0]),'both',1180,1200,True)
        self.origin = self.snap()

    def snap(self):
        if self.stop:
            raise ValueError('unexpected common stop')
        return snapshot(self.m,self.d),self.i,self.cmd.copy()

    def rewind(self,s):
        state,self.i,self.cmd = s
        self.d = restore(self.m,state)
        self.stop = ''

    def step(self,cmd,free=False):
        q,w,pen = yaw_step(self.m,self.d,self.ctl,self.spec,cmd,free)
        r = self.tr[self.i]
        r[:4],r[4:8],r[8:14] = q,cmd,w
        r[14:] = pen,free,*self.d.qfrc_applied[:3]
        self.cmd = cmd
        self.i += 1
        if w[:3]@w[:3]>self.ctl['max_n']**2 or w[3:]@w[3:]>self.ctl['max_nm']**2:
            self.stop = 'load'
        elif self.i==LIMIT:
            self.stop = 'timeout'

    def hold(self,n,free=False):
        for _ in range(n):
            if self.stop:
                break
            self.step(self.cmd,free)

    def move(self,target,n):
        for cmd in np.linspace(self.cmd,target,n+1)[1:]:
            if self.stop:
                break
            self.step(cmd)

    def move_z(self,z,n):
        target = self.cmd.copy()
        target[2] = z
        self.move(target,n)

    def insert(self):
        self.move_z(-11,850 if self.cmd[2]==6 else 450)
        end = self.i if not self.stop else 0
        self.hold(150)
        if not self.stop and self.tr[self.i-1,2]<=-.009:
            self.hold(150,True)
        return end


def simulate(job):
    cfg,c,root = job
    w = World(cfg,c)
    rows = []
    for shift in (0,1,-1):
        w.rewind(w.origin)
        target = START+w.first
        target[:2] += shift/np.sqrt(2)
        w.move(target,200)
        fork = w.snap()
        name = identity(c,shift)
        prefix = sha256(w.tr[:1400].tobytes()).hexdigest()
        traces,results = {},{}

        def finish(end=0):
            tr = w.tr[:w.i].copy()
            digest = sha256(tr.tobytes()).hexdigest()
            if digest not in results:
                traces[digest] = tr
                results[digest] = dict(digest=digest,**score(tr,c,end,w.stop))
            return results[digest]

        once = finish(w.insert())
        for path in ('look','retry'):
            w.rewind(fork)
            fz = ''
            if path=='retry':
                w.move_z(-2,400)
                if not w.stop:
                    fz = probe_fz(w.tr,w.err)
                    if fz>=1:
                        w.move_z(6,400)
            revisit = not w.stop and w.cmd[2]==6
            if revisit:
                w.hold(80)
                sample = w.i
                waiting = w.snap()
            else:
                sample = 0
                direct = finish(w.insert() if not w.stop else 0)
            for cost in COSTS:
                if revisit:
                    w.rewind(waiting)
                    w.hold(cost)
                    obs = observe(w.tr[sample],c,w.cam[1])
                    ready = w.snap()
                    cache = {}
                for view in VIEWS:
                    delta = np.zeros(4)
                    if revisit:
                        delta = decide(obs,view,sample+cost,ready[1])
                        key = tuple(delta)
                        if key not in cache:
                            w.rewind(ready)
                            if delta.any():
                                w.move(w.cmd+delta,200)
                            cache[key] = finish(w.insert())
                        result = cache[key]
                    else:
                        result = direct
                    policies = {'look':result,'once':once} if path=='look' else {'retry':result,'exit':result}
                    if path=='retry' and revisit and view!='both':
                        w.rewind(ready)
                        w.stop = 'exit'
                        policies['exit'] = finish()
                    for policy,outcome in policies.items():
                        used = revisit and policy!='once'
                        action = delta if used and outcome['reason']!='exit' else np.zeros(4)
                        rows.append(dict(parent=name,seed=c['seed'],block=c['block'],yaw_deg=c['yaw_deg'],
                            mu=c['mu'],shift=shift,cost=cost,view=view,policy=policy,prefix=prefix,
                            fz=fz if path=='retry' else '',sample=sample if used else '',
                            arrival=sample+cost if used else '',dx=action[0],dy=action[1],
                            turn=np.degrees(action[3]),**outcome))
        np.savez_compressed(root/(name+'.npz'),**traces)
    return rows


def run():
    with record_run('yaw_sequence',CFG) as rec:
        (rec.path/'protocol.md').write_bytes(PROTOCOL.read_bytes())
        jobs = [(rec.parameters,c,rec.path) for c in design(rec.parameters)]
        with ProcessPoolExecutor(9) as pool:
            rows = [r for part in pool.map(simulate,jobs) for r in part]
        save(rec.path/'episodes.csv',rows)
        rec.summary.update(parents=len(jobs)*3,rows=len(rows),unique=len({r['digest'] for r in rows}))
    print(rec.path)


if __name__=='__main__':
    run()
