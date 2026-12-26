"""Conditional reruns of two observed near-contact differences."""
from concurrent.futures import ProcessPoolExecutor
import csv
from itertools import product
import numpy as np

from .v70_edge import EDGE, BIASES, build, Plant, OUT, rank, SCALE, branch, GRID, score


def run(job):
    (idx,k),tau,mu,rep = job
    seed = 73000+idx+rep*1000
    model = build()
    model.geom_solref[:,0] = tau/1000
    model.geom_friction[:,0] = mu
    with np.load(EDGE/f'p{idx}.npz') as f:
        origin = f['origin']
    with np.load(OUT/'active.npz') as f:
        g = f['model']
    world = Plant(model,origin+[0,0,34,0],seed,True)
    while not world.stop and world.w[2]<=.35 and len(world.raw)<1800:
        world.cycle(world.pose-[0,0,.6,0])
    trigger = len(world.raw)
    until = (trigger//50+1)*50+20
    while not world.stop and len(world.raw)<until:
        world.cycle(world.previous)
    if world.stop or trigger>=1800:
        raise ValueError(job)
    import copy
    choices,_,_,_ = rank(world.pose-origin,world.w,origin[[0,1,3]]+BIASES[k],g,SCALE)
    rows, traces = [], {}
    for method in ('A','V7'):
        sim = copy.copy(world)
        sim.d = copy.copy(world.d)
        sim.raw = world.raw.copy()
        sim.rng = copy.deepcopy(world.rng)
        j = choices[method]
        stop = branch(sim,origin,None if j is None else GRID[j])
        raw = np.asarray(sim.raw)
        key = f'{idx}_{tau}_{mu}_{seed}_{method}'
        traces[key] = raw
        rows.append(dict(parent=idx,theta=k,tau=tau,mu=mu,seed=seed,method=method,
                         goal=j,key=key,**score(raw,stop)))
    return rows,traces


if __name__=='__main__':
    jobs = product([(9,1),(11,0)],[3,5,10],[.18,.30],range(3))
    rows,traces = [],{}
    with ProcessPoolExecutor(6) as pool:
        for r,t in pool.map(run,jobs):
            rows.extend(r)
            traces.update(t)
    np.savez_compressed(EDGE/'sensitivity.npz',**traces)
    with (EDGE/'sensitivity.csv').open('w') as f:
        writer = csv.DictWriter(f,fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
