"""Complete four-action development menu, including actions outside the online gate."""
import csv
import json
from collections import defaultdict
from concurrent.futures import ProcessPoolExecutor
from hashlib import sha256
from math import pi, cos, sin

import numpy as np

from .peg_trigger import grid as prior_grid
from .peg_direction import CFG, ROOT, Outer, config, window, CHANNELS, METRICS, record_run, save

PROTOCOL = ROOT/'docs/reviews/20261223_menu_protocol.md'
CASES = ROOT/'docs/f76c03a_peg_failures.csv'
ACTIONS = ('vision','mean2','mean4','forced4')


def grid(cfg):
    for c in prior_grid(cfg):
        yield c
        if (c['seed_group'],c['mount_mm'],c['delay_ms'],c['noise'])!=(54061300,1,30,'stress'):
            continue
        i = c['seed']-c['seed_group']
        seed = dict(c,batch='seed',seed_group=54061900,seed=54061900+i,parent=f'seed_{i}')
        yield seed
        a = (c['block']+.5)*pi/4
        for mount,offset in [('parallel',0),('opposite',pi),('oblique',pi/4)]:
            x,y = cos(a+offset),sin(a+offset)
            for batch in ('novel','colored'):
                yield dict(seed,batch=batch,parent=f'{batch}_{i}_{mount}',geometry='rot_'+c['geometry'],
                           mu=.22 if c['mu']==.18 else .26,mount_x=x,mount_y=y,
                           error_x=c['camera_mm']*cos(a)+x,error_y=c['camera_mm']*sin(a)+y)


def settings(cfg,c):
    p = config(cfg,c)
    if c['batch']=='colored':
        p['noise_ar'] = .8
        p['profiles']['base']['drift_n_s'] = .4
    return p


def previous():
    old = defaultdict(dict)
    for stage in ('direction','trigger'):
        folder = ROOT/'docs/evidence'/stage
        index = json.loads((folder/'index.json').read_bytes())
        path = folder/'episodes.csv'
        if sha256(path.read_bytes()).hexdigest()!=index['sha256']:
            raise ValueError(stage)
        root = ROOT/'outputs'/('peg_'+stage)/index['run']
        with path.open() as f:
            for r in csv.DictReader(f):
                name,m = r['parent'],r['method']
                if m not in ACTIONS:
                    continue
                if m in old[name] and old[name][m][1]['digest']!=r['digest']:
                    raise ValueError(name)
                old[name][m] = (root,r)
    return old


def simulate(job):
    cfg,c,root,sources = job
    name = c['parent']
    w = Outer(settings(cfg,c),c)
    prefix = sha256(w.tr[:620].tobytes()).hexdigest()
    obs = {f'{k}_{i}':x for i,v in enumerate(window(w.tr,c['delay_ms'])) for k,x in zip(CHANNELS,v)}
    traces,rows = {},[]
    for m in ACTIONS:
        if m in sources:
            folder,r = sources[m]
            with np.load(folder/(name+'.npz')) as data:
                tr = data[m]
            if sha256(tr.tobytes()).hexdigest()!=r['digest']:
                raise ValueError(name)
        else:
            tr,r = w.run_loop(m,'50')
        if sha256(tr[:620].tobytes()).hexdigest()!=prefix:
            raise ValueError('fork mismatch '+name)
        traces[m] = tr
        rows.append(dict(**c,**obs,method=m,**{k:r[k] for k in METRICS},
                         peak_n=np.linalg.norm(tr[:,6:9],axis=1).max(),depth_mm=-tr[-1,2],
                         progress_mm=-tr[:,2].min(),prefix=prefix,digest=sha256(tr.tobytes()).hexdigest(),
                         reused=m in sources))
    np.savez_compressed(root/(name+'.npz'),**traces)
    return rows


def run():
    old = previous()
    with CASES.open(encoding='utf-8-sig') as f:
        targets = {r['parent'] for r in csv.DictReader(f)}
    with record_run('peg_menu',CFG) as rec:
        for path in (PROTOCOL,CASES):
            (rec.path/path.name).write_bytes(path.read_bytes())
        cases = sorted(grid(rec.parameters),key=lambda c:c['parent'] not in targets)
        jobs = [(rec.parameters,c,rec.path,old.get(c['parent'],{})) for c in cases]
        with ProcessPoolExecutor(9) as pool:
            with (rec.path/'episodes.csv').open('w',newline='') as f:
                for i,rows in enumerate(pool.map(simulate,jobs)):
                    if not i:
                        writer = csv.DictWriter(f,fieldnames=list(rows[0]))
                        writer.writeheader()
                    writer.writerows(rows)
                    if i%50==13:
                        f.flush()
        rec.summary.update(parents=len(jobs),rows=len(jobs)*4,reused=sum(map(len,old.values())))
    print(rec.path)


if __name__=='__main__':
    run()
