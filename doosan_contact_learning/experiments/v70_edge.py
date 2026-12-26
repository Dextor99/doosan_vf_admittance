"""Exploratory grid-boundary checks with an explicit post-contact camera wait."""
import copy
import csv
import hashlib
from concurrent.futures import ProcessPoolExecutor
from itertools import product

import numpy as np

from .v70_pairs import Plant, build, branch, score, OUT, GRID, rank, SCALE

EDGE = OUT/'edge'
BIASES = np.array([[x,y,np.radians(a)] for x,y in [(1,0),(-1,0),(0,1),(0,-1)] for a in (-2,2)])


def trial(job):
    idx,(distance,sign,stress) = job
    origin = np.array([distance/np.sqrt(2)]*2+[0,np.radians(sign*5.5)])
    world = Plant(build(),origin+[0,0,34,0],73000+idx,stress)
    for _ in range(180):
        if world.stop or world.w[2]>.35:
            break
        world.cycle(world.pose-[0,0,.6,0])
    trigger = len(world.raw)
    sample = (trigger//50+1)*50
    while not world.stop and len(world.raw)<sample+20:
        world.cycle(world.previous)
    if world.stop or trigger==1800:
        raise ValueError((job,world.stop))
    fork = len(world.raw)
    with np.load(OUT/'active.npz') as f:
        g = f['model']
    rows, archive, cache = [], {}, {}
    for k,bias in enumerate(BIASES):
        est = origin[[0,1,3]]+bias
        choices,cost,nominal,worst = rank(world.pose-origin,world.w,est,g,SCALE)
        for method in ('visual','A','N','V7','moment','MN','MV'):
            j = choices[method]
            if j not in cache:
                sim = copy.copy(world)
                sim.d = copy.copy(world.d)
                sim.raw = world.raw.copy()
                sim.rng = copy.deepcopy(world.rng)
                stop = branch(sim,origin,None if j is None else GRID[j])
                raw = np.asarray(sim.raw)
                digest = hashlib.sha256(raw.tobytes()).hexdigest()
                archive[digest] = raw
                cache[j] = dict(stop=stop,digest=digest,**score(raw,stop))
            rows.append(dict(parent=idx,distance=distance,sign=sign,stress=stress,bias=k,
                             trigger=trigger,sample=sample,fork=fork,fz=world.w[2],method=method,
                             goal=j,base_cost=None if j is None else cost[j],
                             nominal=None if j is None else nominal[j],
                             worst=None if j is None else worst[j],**cache[j]))
    np.savez_compressed(EDGE/f'p{idx}.npz',origin=origin,observed_w=world.w,biases=BIASES,**archive)
    return rows


if __name__=='__main__':
    EDGE.mkdir(exist_ok=True)
    jobs = enumerate(product([-5,-1,1,5],[-1,1],[False,True]))
    with ProcessPoolExecutor(6) as pool:
        rows = [r for group in pool.map(trial,jobs) for r in group]
    with (EDGE/'pairs.csv').open('w') as f:
        writer = csv.DictWriter(f,fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
