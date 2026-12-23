"""Reconcile historical yaw trials and quantify paired visibility and translation effects."""
import argparse
from collections import defaultdict
import csv
from hashlib import sha256
import json
from statistics import mean
import numpy as np

from .joint_yaw import CFG, ROOT, PROTOCOL, VIEWS, decision, save

OUT = ROOT/'docs/evidence/joint'
OLD = ROOT/'docs/evidence/peg_factorial/yaw.csv'


def rows(path):
    with path.open() as f:
        return list(csv.DictReader(f))


def verify_trace(tr,r):
    if (sha256(tr.tobytes()).hexdigest()!=r['digest'] or
            sha256(tr[:1200].tobytes()).hexdigest()!=r['prefix']):
        raise ValueError('trace mismatch')
    f = np.linalg.norm(tr[:,8:11],axis=1)
    np.testing.assert_allclose([len(tr)*.001,f.max(),f.sum()*.001],
                               [float(r[k]) for k in ('time_s','peak_n','impulse_ns')],rtol=1e-12)
    load = (f>12)|(np.linalg.norm(tr[:,11:14],axis=1)>.5)
    if load[:-1].any() or str(load[-1])!=r['load']:
        raise ValueError('load')
    np.testing.assert_allclose(tr[1399,[4,5,7]],
        [float(r['dx'])+float(r.get('shift',0)),float(r['dy']),np.deg2rad(float(r['turn']))],atol=1e-12)
    if r['completed']=='True' and (len(tr)!=2550 or not tr[-150:,15].all()):
        raise ValueError('release')


def read(path,raw=None):
    cfg = json.loads(CFG.read_bytes())
    old = {(r['parent'],r['turn']):r for r in rows(OLD)}
    expected = {(str(seed),f'I_{b}_{a}_{mu}') for seed in (cfg['seed'],540620)
                for b in range(8) for a in (-6,0,6) for mu in cfg['friction']}
    groups = defaultdict(dict)
    for r in rows(path):
        seed,name = r['seed'],r['parent']
        group = groups[seed,name]
        k = int(r['mm']),int(r['turn'])
        if k in group or name!=f"I_{r['block']}_{r['yaw_deg']}_{r['mu']}":
            raise ValueError(name)
        if int(seed)==cfg['seed'] and k[0]==2:
            if any(r[key]!=val for key,val in old[name,r['turn']].items()):
                raise ValueError('historical branch '+name)
        if r['visible']=='True' and float(r['angle_1120'])!=float(r['angle_obs']):
            raise ValueError('view mismatch')
        if r['completed']!=str(r['load']=='False' and all(r[f]=='True' for f in ('legal','held','stable'))):
            raise ValueError('score mismatch')
        if raw:
            with np.load(raw/seed/f'{name}_{k[0]}_{k[1]}.npz') as data:
                verify_trace(data['trace'],r)
        group[k] = r
    if expected!=groups.keys():
        raise ValueError('grid coverage')
    for key,g in groups.items():
        if g.keys()!={(mm,t) for mm in (0,2,4) for t in (0,-6,6)}:
            raise ValueError('action coverage')
        if len({(r['prefix'],r['angle_1120'],r['angle_1130']) for r in g.values()})!=1:
            raise ValueError('not paired')
        for mm,t in g:
            for axis in ('dx','dy'):
                if float(g[mm,t][axis])!=mm/2*float(g[2,0][axis]):
                    raise ValueError('translation mismatch')
    return groups


def summarize(groups):
    parents,pairs = [],[]
    for (seed,name),g in groups.items():
        r = g[2,0]
        moves = {v:decision(r,v) for v in VIEWS}
        moves['legacy'] = int(r['visual'])
        ok = {k for k,v in g.items() if v['completed']=='True'}
        parents.append(dict(seed=seed,parent=name,block=r['block'],triple=sum(m==2 for m,t in ok),
            nine=len(ok),distinct=len({(v['dx'],v['dy'],v['turn']) for v in g.values()}),
            feasible=' '.join(f'{m}/{t}' for m,t in sorted(ok)),**moves))
        for view,turn in moves.items():
            for mm in (0,2,4):
                a,b = g[2,0],g[mm,turn]
                held = (2,0) in ok
                good = (mm,turn) in ok
                ref = (2,turn) in ok
                pairs.append(dict(seed=seed,parent=name,block=r['block'],view=view,mm=mm,turn=turn,
                    completed=good,load=b['load']=='True',win=good and not held,loss=held and not good,
                    vs2_win=good and not ref,vs2_loss=ref and not good,both=good and held,
                    delta_ns=float(b['impulse_ns'])-float(a['impulse_ns']) if good and held else '',
                    delta_s=float(b['time_s'])-float(a['time_s']) if good and held else ''))
    stats = []
    bins = defaultdict(list)
    for r in pairs:
        for block in ('all',r['block']):
            bins[r['seed'],r['view'],r['mm'],block].append(r)
    for (seed,view,mm,block),part in bins.items():
        row = dict(seed=seed,view=view,mm=mm,block=block,n=len(part))
        for k in ('completed','load','win','loss','vs2_win','vs2_loss','both'):
            row[k] = sum(r[k] for r in part)
        for k in ('delta_ns','delta_s'):
            row[k] = mean(r[k] for r in part if r['both']) if row['both'] else ''
        stats.append(row)
    return {'parents.csv':parents,'pairs.csv':pairs,'summary.csv':stats}


def review(export=None,raw=False):
    review_tables(export,raw,'joint_yaw',OUT,PROTOCOL,read,summarize)


def review_tables(export,raw,stage,out,protocol,reader,aggregate):
    if export:
        root = ROOT/'outputs'/stage/export
        manifest = json.loads((root/'manifest.json').read_bytes())
        if (manifest['status']!='completed' or manifest['run_id']!=export or
                (root/'protocol.md').read_bytes()!=protocol.read_bytes() or
                (root/'config.json').read_bytes()!=CFG.read_bytes()):
            raise ValueError('archive mismatch')
        index = dict(run=export,sha256=manifest['artifact_sha256']['episodes.csv'])
        path = root/'episodes.csv'
    else:
        index = json.loads((out/'index.json').read_bytes())
        root = ROOT/'outputs'/stage/index['run']
        path = out/'episodes.csv'
    if sha256(path.read_bytes()).hexdigest()!=index['sha256']:
        raise ValueError('episode checksum')
    groups = reader(path,root if raw or export else None)
    result = aggregate(groups)
    if export:
        out.mkdir(exist_ok=True)
        (out/'index.json').write_text(json.dumps(index,indent=2)+'\n')
        (out/'episodes.csv').write_bytes(path.read_bytes())
    for file,table in result.items():
        if export:
            save(out/file,table)
        if rows(out/file)!=[{k:str(v) for k,v in r.items()} for r in table]:
            raise ValueError(file)
    print(len(groups),'parents,',sum(map(len,groups.values())),'branches verified')


if __name__=='__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--export')
    parser.add_argument('--raw',action='store_true')
    review(**vars(parser.parse_args()))
