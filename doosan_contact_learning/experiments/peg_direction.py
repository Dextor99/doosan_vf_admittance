"""Paired direction-only ablation for two frozen peg triggers."""
from collections import defaultdict
from concurrent.futures import ProcessPoolExecutor
import csv
from hashlib import sha256
import json

import numpy as np

from contact_sim.paired_v54 import forced_axis
from .peg_weak import ACTIONS, CHANNELS, CFG, ROOT, Outer, choices, config, parents, record_run, save

PROTOCOL = ROOT/'docs/reviews/20261223_direction_protocol.md'
OLD = ROOT/'docs/evidence/weak'
MODES = ('single','mean4','guard')
TRIGGERS = ('gate4','weak2')
METRICS = ('completed','reason','impulse_ns','time_s','move_x','move_y',
           'decision_ms','arrival_ms','last_sample_ms')


def grid(cfg):
    for c in parents(cfg):
        yield dict(c,batch='original')
        seed = c['seed_group']+200
        yield dict(c,batch='fresh',seed=c['seed']+200,seed_group=seed,
                   parent=str(seed)+'_'+c['parent'].split('_',1)[1])


def window(tr,delay):
    zero = tr[delay:delay+100:5,12:18].mean(axis=0)
    return tr[600:620:5,12:18]-zero


def methods(frames):
    current,avg = forced_axis(frames[-1]),forced_axis(frames.mean(axis=0))
    result = {}
    for trigger,mm in choices(frames[-1]).items():
        single = ACTIONS[mm]
        result[trigger+'_single'] = single
        result[trigger+'_mean4'] = f'mean{mm}' if mm else single
        result[trigger+'_guard'] = 'vision' if current@avg<=0 else single
    return result


def previous():
    index = json.loads((OLD/'index.json').read_bytes())
    path = OLD/'episodes.csv'
    if sha256(path.read_bytes()).hexdigest()!=index['sha256']:
        raise ValueError('weak episodes changed')
    data = defaultdict(dict)
    with path.open() as f:
        for r in csv.DictReader(f):
            data[r['parent']][r['method']] = r
    return ROOT/'outputs/peg_weak'/index['run'],data


def simulate(job):
    return simulate_menu(job,methods,weak_archive=True)


def simulate_menu(job,select,*,weak_archive=False):
    """Replay cached actions and run any missing forks on a matched prefix."""
    cfg,c,root,archive,old = job
    name = c['parent']
    traces = {}
    world = None
    if old:
        with np.load(archive/(name+'.npz')) as z:
            for method,r in old.items():
                tr = z['a'+r['mm'] if weak_archive else method]
                if sha256(tr.tobytes()).hexdigest()!=r['digest']:
                    raise ValueError(name)
                traces[method] = tr
        prefix = next(iter(traces.values()))[:620]
    else:
        world = Outer(config(cfg,c),c)
        prefix = world.tr[:world.k]
    frames = window(prefix,c['delay_ms'])
    menu = select(frames)
    obs = {f'{k}_{i}':x for i,v in enumerate(frames) for k,x in zip(CHANNELS,v)}
    rows = []
    for method in sorted(set(menu.values())):
        if method in traces:
            tr,r = traces[method],old[method]
        else:
            if world is None:
                world = Outer(config(cfg,c),c)
            tr,r = world.run_loop(method,'50')
            traces[method] = tr
        if not np.array_equal(tr[:620],prefix):
            raise ValueError('fork mismatch '+name)
        rows.append(dict(**c,**obs,method=method,**{k:r[k] for k in METRICS},
                         digest=sha256(tr.tobytes()).hexdigest(),
                         prefix=sha256(prefix.tobytes()).hexdigest()))
        if not weak_archive:
            sample = int(tr[619,19])
            rows[-1].update(sample_force_n=np.linalg.norm(tr[sample,6:9]),reused=method in old)
    np.savez_compressed(root/(name+'.npz'),**{m:traces[m] for m in sorted(set(menu.values()))})
    return rows


def run():
    archive,old = previous()
    with record_run('peg_direction',CFG) as rec:
        (rec.path/'protocol.md').write_bytes(PROTOCOL.read_bytes())
        (rec.path/'previous.json').write_bytes((OLD/'index.json').read_bytes())
        jobs = [(rec.parameters,c,rec.path,archive,old.get(c['parent'],{})) for c in grid(rec.parameters)]
        with ProcessPoolExecutor(9) as pool:
            rows = [r for group in pool.map(simulate,jobs) for r in group]
        save(rec.path/'episodes.csv',rows)
        rec.summary.update(parents=len(jobs),trajectories=len(rows),reused=sum(map(len,old.values())))
    print(rec.path)


if __name__=='__main__':
    run()
