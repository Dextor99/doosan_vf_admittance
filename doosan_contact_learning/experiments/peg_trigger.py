"""Compare trigger timing with fixed four-frame direction and amplitude."""
from collections import defaultdict
from concurrent.futures import ProcessPoolExecutor
import csv
from hashlib import sha256
import json

import numpy as np

from .peg_direction import (CFG, ROOT, grid as direction_grid, parents, record_run,
                            save, simulate_menu)

PROTOCOL = ROOT/'docs/reviews/20261223_trigger_protocol.md'
OLD = ROOT/'docs/evidence/direction'
RULES = ('last','mean','rescue')


def grid(cfg):
    yield from direction_grid(cfg)
    for c in parents(cfg):
        base = c['seed_group']+400
        yield dict(c,batch='confirm',seed=c['seed']+400,seed_group=base,
                   parent=str(base)+'_'+c['parent'].split('_',1)[1])


def directional(v):
    return np.linalg.norm(v[3:5])>=.006 or np.linalg.norm(v[:2])>=.45


def methods(frames):
    last,avg = frames[-1],frames.mean(axis=0)
    direct,filtered = directional(last),directional(avg)
    gates = dict(last=last[2]>=1 and direct,mean=avg[2]>=1 and filtered,
                 rescue=last[2]>=1 and (direct or filtered))
    return {rule:'mean4' if fire else 'vision' for rule,fire in gates.items()}


def previous():
    index = json.loads((OLD/'index.json').read_bytes())
    path = OLD/'episodes.csv'
    if sha256(path.read_bytes()).hexdigest()!=index['sha256']:
        raise ValueError('direction episodes changed')
    data = defaultdict(dict)
    with path.open() as f:
        for r in csv.DictReader(f):
            if r['method'] in ('vision','mean4'):
                data[r['parent']][r['method']] = r
    return ROOT/'outputs/peg_direction'/index['run'],data


def simulate(job):
    return simulate_menu(job,methods)


def run():
    archive,old = previous()
    with record_run('peg_trigger',CFG) as rec:
        (rec.path/'protocol.md').write_bytes(PROTOCOL.read_bytes())
        (rec.path/'previous.json').write_bytes((OLD/'index.json').read_bytes())
        jobs = [(rec.parameters,c,rec.path,archive,
                 {} if c['batch']=='confirm' else old[c['parent']]) for c in grid(rec.parameters)]
        with ProcessPoolExecutor(9) as pool:
            rows = [r for group in pool.map(simulate,jobs) for r in group]
        save(rec.path/'episodes.csv',rows)
        rec.summary.update(parents=len(jobs),trajectories=len(rows),reused=sum(r['reused'] for r in rows))
    print(rec.path)


if __name__=='__main__':
    run()
