"""Independent re-view decision and matched grasp shift checks."""
import argparse
from collections import defaultdict
from statistics import mean
import numpy as np
from .joint_review import OUT as JOINT, review_tables, rows, verify_trace
from .yaw_recovery import POLICIES, PROTOCOL, ROOT, select

OUT = ROOT/'docs/evidence/recovery'


def read(path,raw=None):
    old = {(r['seed'],r['parent'],int(r['turn'])):r for r in rows(JOINT/'episodes.csv') if r['mm']=='2'}
    groups = defaultdict(dict)
    for r in rows(path):
        seed,name = r['seed'],r['parent']
        g = groups[seed,name]
        shift,policy = int(r['shift']),r['policy']
        if (shift,policy) in g:
            raise ValueError('duplicate')
        original = old[seed,name,0]
        axis = np.array([float(original[k])/2 for k in ('dx','dy')])
        xy = np.array([float(r[k]) for k in ('obs_x','obs_y')])
        unit,turn = select(axis,original,xy)[policy]
        np.testing.assert_allclose(2*unit,[float(r['dx']),float(r['dy'])],atol=1e-12)
        if (int(r['turn'])!=turn or r['prefix']!=original['prefix'] or
                r['completed']!=str(r['load']=='False' and all(r[f]=='True' for f in ('legal','held','stable')))):
            raise ValueError(name)
        if not shift and policy in ('hidden','yaw'):
            if old[seed,name,turn]['digest']!=r['digest']:
                raise ValueError('joint baseline mismatch')
        if raw:
            with np.load(raw/seed/f'{name}_{shift}_{policy}.npz') as data:
                tr = data['trace']
            verify_trace(tr,r)
            angle = int(r['block'])*np.pi/4
            rng = np.random.default_rng([int(seed),int(r['block']),189])
            np.testing.assert_allclose(xy,tr[1120,:2]*1000+3*np.array([np.cos(angle),np.sin(angle)])
                                       +rng.normal(0,1,2),atol=1e-12)
        g[shift,policy] = r
    if groups.keys()!={(s,n) for s,n,t in old}:
        raise ValueError('parent coverage')
    for g in groups.values():
        if g.keys()!={(s,p) for s in (-1,0,1) for p in POLICIES}:
            raise ValueError('policy coverage')
        if len({(r['obs_x'],r['obs_y']) for r in g.values()})!=1:
            raise ValueError('different observations')
    return groups


def summarize(groups):
    pairs = []
    bins = defaultdict(list)
    for (seed,name),g in groups.items():
        for (shift,policy),r in g.items():
            a = g[shift,'yaw']
            ok,ref = r['completed']=='True',a['completed']=='True'
            row = dict(seed=seed,parent=name,block=r['block'],shift=shift,policy=policy,
                       completed=ok,load=r['load']=='True',unstable=r['stable']=='False' and r['load']=='False',
                       win=ok and not ref,loss=ref and not ok,both=ok and ref,
                       delta_ns=float(r['impulse_ns'])-float(a['impulse_ns']) if ok and ref else '',
                       delta_s=float(r['time_s'])-float(a['time_s']) if ok and ref else '')
            pairs.append(row)
            for block in ('all',r['block']):
                bins[seed,shift,policy,block].append(row)
            if r['block']!='0':
                bins[seed,shift,policy,'others'].append(row)
    stats = []
    for (seed,shift,policy,block),part in bins.items():
        r = dict(seed=seed,shift=shift,policy=policy,block=block,n=len(part))
        for key in ('completed','load','unstable','win','loss','both'):
            r[key] = sum(p[key] for p in part)
        for k in ('delta_ns','delta_s'):
            r[k] = mean(p[k] for p in part if p['both']) if r['both'] else ''
        stats.append(r)
    return {'pairs.csv':pairs,'summary.csv':stats}


if __name__=='__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--export')
    parser.add_argument('--raw',action='store_true')
    args = parser.parse_args()
    review_tables(args.export,args.raw,'yaw_recovery',OUT,PROTOCOL,read,summarize)
