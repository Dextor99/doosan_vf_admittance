"""Matched replay and causal outer-loop admittance on the V5.4 development grid."""
import argparse
import csv
from concurrent.futures import ProcessPoolExecutor
from hashlib import sha256
import numpy as np
from .peg_factorial import CFG, ROOT, World, design, settings, record_run, save

PROTOCOL = ROOT/'docs/reviews/20261223_response_protocol.md'
LOOPS = ('off','50','100','200','variable')
CASES = ('baseline','parallel','oblique','lag')


def update(offset, force, loop, period=.005):
    """Displacements in mm, forces in N. Exact ZOH solution before saturation."""
    damping = (200-150*min(1.,np.linalg.norm(force)/2)
               if loop=='variable' else float(loop))
    delta = (5*force-offset)*(-np.expm1(-200*period/damping))
    offset = offset + delta/max(1.,np.linalg.norm(delta)/(20*period))
    return offset/max(1.,np.linalg.norm(offset)/2)


class Outer(World):
    def run_loop(self, method, loop, *, fixed_axis=None):
        self.loop = loop
        self.offset = np.zeros(2)
        self.continuations.clear()
        return self.run(method, fixed_axis=fixed_axis)

    def step(self, phase):
        if phase!=5 or self.loop=='off':
            return super().step(phase)
        if self.i%self.period==0:
            self.offset = update(self.offset,self.frames()[-1,:2],self.loop,self.period*self.dt)
        nominal = self.ref
        self.ref = nominal.copy()
        self.ref[:2] += self.offset
        super().step(phase)
        self.ref = nominal


def metrics(tr, dt):
    force = np.linalg.norm(tr[:,6:9],axis=1)
    k = int(force.argmax())
    mean = np.convolve(force,np.ones(round(5/dt))/round(5/dt),'valid')
    return dict(peak=force[k],peak_ms=k*dt,phase=int(tr[k,18]),mean5=mean.max(),
                contact_ms=int(np.argmax(force>0))*dt if force.any() else -1)


def frozen(w, base):
    ratio = round(1/w.cfg['dt_ms'])
    if ratio not in (1,2) or w.k!=620*ratio:
        raise ValueError('unexpected time base')
    if not np.allclose(w.tr[ratio-1:w.k:ratio,3:6],base[:620,3:6],rtol=0,atol=1e-10):
        raise ValueError('prefix commands')
    for i in range(w.k,len(base)*ratio):
        if w.stop:
            break
        j = i//ratio
        w.ref = base[j,3:6] if ratio==1 or i%2 else (base[j-1,3:6]+base[j,3:6])/2
        w.step(int(base[j,18]))
    return w.tr[:w.i].copy()


def simulate(job):
    cfg,c,root,batch,old = job
    path = root/c['parent']
    path.mkdir()
    rows = []
    w = Outer(settings(cfg,c),c)
    for method in (('vision','moment','moment4','long') if batch=='numeric' else ('moment','moment4')):
        for loop in (('off',) if batch=='numeric' else LOOPS):
            tr,r = w.run_loop(method,loop)
            digest = sha256(tr.tobytes()).hexdigest()
            if loop=='off' and digest!=old[c['parent'],method]:
                raise ValueError((c['parent'],method,'changed simulation'))
            row = dict(parent=c['parent'],geometry=c['geometry'],variant=c['variant'],
                       camera_mm=c['camera_mm'],block=c['block'],loop=loop,**r,digest=digest)
            traces = dict(trace=tr)
            if batch=='numeric':
                base = np.load(root/(c['geometry']+'_original')/(method+'_off.npz'))['trace']
                replay = frozen(World(settings(cfg,c),c),base)
                traces['replay'] = replay
                dt = w.cfg['dt_ms']
                n = int(min(len(base),len(tr)*dt,len(replay)*dt))
                row.update(window_ms=n,full_base=metrics(base,1)['peak'],
                           replay_digest=sha256(replay.tobytes()).hexdigest())
                for label,x,h in [('base',base,1),('fixed',replay,dt),('online',tr,dt)]:
                    row.update({label+'_'+k:v for k,v in metrics(x[:round(n/h)],h).items()})
            else:
                start = np.flatnonzero(tr[:,18]==5)[0]
                row.update(prefix=sha256(tr[:start].tobytes()).hexdigest(),
                           offset_mm=np.linalg.norm(tr[start:,3:5]-[r['move_x'],r['move_y']],axis=1).max())
            np.savez_compressed(path/(method+'_'+loop+'.npz'),**traces)
            rows.append(row)
    return rows


def run(batch):
    folder = ROOT/'docs/evidence/peg_factorial'
    with (folder/(batch+'.csv')).open() as f:
        old = {(r['parent'],r['method']):r['digest'] for r in csv.DictReader(f)}
    with record_run('response_'+batch,CFG) as rec:
        (rec.path/'protocol.md').write_bytes(PROTOCOL.read_bytes())
        jobs = []
        for c in design(rec.parameters,batch):
            if batch=='numeric' and c['variant']=='original':
                w = World(settings(rec.parameters,c),c)
                path = rec.path/c['parent']
                path.mkdir()
                for method in ('vision','moment','moment4','long'):
                    tr,_ = w.run(method)
                    if sha256(tr.tobytes()).hexdigest()!=old[c['parent'],method]:
                        raise ValueError(c['parent'])
                    np.savez_compressed(path/(method+'_off.npz'),trace=tr)
            elif batch=='numeric' or c['variant'] in CASES:
                jobs.append((rec.parameters,c,rec.path,batch,old))
        with ProcessPoolExecutor(9) as pool:
            rows = [row for group in pool.map(simulate,jobs) for row in group]
        save(rec.path/'episodes.csv',rows)
        rec.summary.update(rows=len(rows),parents=len(jobs))
    print(rec.path)


if __name__=='__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('batch',choices=('numeric','stress'))
    run(parser.parse_args().batch)
