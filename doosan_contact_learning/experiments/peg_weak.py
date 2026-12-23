"""Frozen weak-contact rule comparison on paired development simulations."""
from concurrent.futures import ProcessPoolExecutor
from hashlib import sha256
from math import cos, sin, pi

import numpy as np

from .first_step_review import exploratory, rules
from .peg_first_step import ACTIONS, CHANNELS, CFG, ROOT, Outer, design, settings, record_run, save

PROTOCOL = ROOT/'docs/reviews/20261223_weak_protocol.md'


def parents(cfg):
    grid = (c for c in design(cfg,'main') if c['variant']=='first')
    for i,c in enumerate(grid):
        a = c['block']*pi/4
        for base in (54061300,54061400):
            for mount in (0,1):
                x,y = -mount*sin(a),mount*cos(a)
                for delay in (10,30):
                    for noise in ('base','stress'):
                        name = f'{base}_{i}_{mount}_{delay}_{noise}'
                        yield dict(c, parent=name, seed=base+i, seed_group=base, variant='weak',
                                   mount_mm=mount, mount_x=x, mount_y=y, error_x=c['error_x']+x,
                                   error_y=c['error_y']+y, delay_ms=delay, noise=noise)


def config(cfg,c):
    p = cfg['profiles']
    sd = {k:p[c['noise']][k] for k in ('force_sd_n','moment_sd_nm')}
    profile = dict(p['base'],delay_ms=c['delay_ms'],**sd)
    return dict(settings(cfg,c),profiles=dict(p,base=profile))


def choices(v):
    return {'gate4':rules(v)['gate4'],'weak2':exploratory(v)}


def simulate(job):
    cfg,c,root = job
    w = Outer(config(cfg,c),c)
    v = w.tr[w.k-1,12:18]-w.tr[w.delay:w.delay+20*w.period:w.period,12:18].mean(axis=0)
    moves = choices(v)
    traces,rows = {},[]
    for mm in sorted(set(moves.values())):
        tr,r = w.run_loop(ACTIONS[mm],'50')
        traces[f'a{mm}'] = tr
        sample = int(tr[w.k-1,19])
        rows.append(dict(**c,**r,**dict(zip(CHANNELS,v)),**moves,mm=mm,
                         true_fz=tr[sample,8],true_force=np.linalg.norm(tr[sample,6:9]),
                         prefix=sha256(tr[:w.k].tobytes()).hexdigest(),
                         digest=sha256(tr.tobytes()).hexdigest()))
    if len({r['prefix'] for r in rows})!=1:
        raise ValueError(c['parent'])
    np.savez_compressed(root/(c['parent']+'.npz'),**traces)
    return rows


def run():
    with record_run('peg_weak',CFG) as rec:
        (rec.path/'protocol.md').write_bytes(PROTOCOL.read_bytes())
        jobs = [(rec.parameters,c,rec.path) for c in parents(rec.parameters)]
        with ProcessPoolExecutor(9) as pool:
            rows = [r for group in pool.map(simulate,jobs) for r in group]
        save(rec.path/'episodes.csv',rows)
        rec.summary.update(parents=len(jobs),trajectories=len(rows))
    print(rec.path)


if __name__=='__main__':
    run()
