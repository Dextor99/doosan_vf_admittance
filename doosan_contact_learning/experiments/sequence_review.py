"""Check the D-slot action forks, observation timing, deadline and paired outcomes."""
import argparse
from collections import defaultdict
from hashlib import sha256
from itertools import product
import json
from statistics import mean

import numpy as np

from .joint_review import rows,review_tables
from .yaw_sequence import (CFG,ROOT,PROTOCOL,COSTS,VIEWS,POLICIES,LIMIT,design,identity,
                           noise,observe,errors,decide,probe_fz,score)

OUT = ROOT/'docs/evidence/sequence'
KEYS = set(product(COSTS,VIEWS,POLICIES))


def audit_record(tr,c,r,err,cam):
    policy,view = r['policy'],r['view']
    sample,arrival = int(r['sample'] or 0),int(r['arrival'] or 0)
    trial = policy in ('retry','exit')
    if sha256(tr[:1400].tobytes()).hexdigest()!=r['prefix']:
        raise ValueError('fork prefix')
    first = decide(observe(tr[1120],c,cam[0]),'both',1180,1200,True)
    first[:2] += int(r['shift'])/np.sqrt(2)
    first[2] = 6
    np.testing.assert_allclose(tr[1399,4:8],first,atol=1e-12)
    fz = probe_fz(tr,err) if trial and len(tr)>=1800 and tr[1799,6]==-2 else None
    if r['fz']!='':
        if fz is None or not np.isclose(fz,float(r['fz']),rtol=0,atol=1e-12):
            raise ValueError('force mismatch')
    elif fz is not None and len(tr)>1800:
        raise ValueError('missing probe')
    retreat = trial and fz is not None and fz>=1
    expected = 1480 if policy=='look' else 2280 if retreat else 0
    if sample!=expected and not (r['reason']=='load' and len(tr)<=expected and not sample):
        raise ValueError('sample mismatch')
    if sample and (arrival!=sample+int(r['cost']) or arrival>len(tr)):
        raise ValueError('causality')
    if not sample and arrival:
        raise ValueError('unexpected observation')
    exiting = policy=='exit' and sample and view!='both'
    if bool(exiting)!=(r['reason']=='exit') or (exiting and len(tr)!=arrival):
        raise ValueError('exit mismatch')
    delta = np.zeros(4)
    if sample and not exiting:
        v = observe(tr[sample],c,cam[1])
        if view not in ('xy','both'):
            v[:2] = np.nan
        if view not in ('yaw','both'):
            v[2] = np.nan
        delta = decide(v,view,arrival,arrival)
    np.testing.assert_allclose([float(r['dx']),float(r['dy']),float(r['turn'])],
                               [*delta[:2],np.degrees(delta[3])],atol=1e-12)
    if sample:
        np.testing.assert_allclose(tr[sample:arrival,4:8],np.tile(first,(arrival-sample,1)),atol=1e-12)
        if delta.any():
            np.testing.assert_allclose(tr[arrival+199,4:8],first+delta,atol=1e-12)
    expected_end = (arrival+200*int(delta.any())+850) if sample else 2250
    end = int(r['end_ms'])
    if (end and end!=expected_end) or (not end and not exiting and len(tr)>expected_end):
        raise ValueError('insertion timing')


def audit_archive(root,name,c,g,cfg):
    err = noise(dict(cfg,seed=c['seed']),c)
    cam = errors(c)
    by_digest = defaultdict(list)
    for r in g.values():
        by_digest[r['digest']].append(r)
    with np.load(root/(name+'.npz')) as data:
        if set(data.files)!=by_digest.keys():
            raise ValueError('trace coverage')
        for digest,records in by_digest.items():
            tr = data[digest]
            if sha256(tr.tobytes()).hexdigest()!=digest or not np.isfinite(tr).all():
                raise ValueError('invalid trajectory')
            load = (np.linalg.norm(tr[:,8:11],axis=1)>12)|(np.linalg.norm(tr[:,11:14],axis=1)>.5)
            if load[:-1].any() or len(tr)>LIMIT:
                raise ValueError('late stop')
            stop = 'load' if load[-1] else 'timeout' if len(tr)==LIMIT else (
                'exit' if records[0]['reason']=='exit' else '')
            endpoint = score(tr,c,int(records[0]['end_ms']),stop)
            for r in records:
                if any(str(v)!=r[k] for k,v in endpoint.items()):
                    raise ValueError((name,'endpoint',endpoint,r))
                audit_record(tr,c,r,err,cam)


def read(path,raw=None):
    cfg = json.loads(CFG.read_bytes())
    expected = {identity(c,s):(c,s) for c in design(cfg) for s in (0,1,-1)}
    groups = defaultdict(dict)
    for r in rows(path):
        name = r['parent']
        c,s = expected[name]
        key = (int(r['cost']),r['view'],r['policy'])
        if (key in groups[name] or int(r['shift'])!=s or
                any(r[k]!=str(c[k]) for k in ('block','seed','yaw_deg','mu'))):
            raise ValueError('unexpected trial')
        groups[name][key] = r
    if expected.keys()!=groups.keys():
        raise ValueError('missing parent')
    for name,g in groups.items():
        if g.keys()!=KEYS or len({r['prefix'] for r in g.values()})!=1:
            raise ValueError('coverage')
        if len({r['digest'] for r in g.values() if r['policy']=='once'})!=1:
            raise ValueError('baseline changed')
        for cost,view in product(COSTS,VIEWS):
            retry,leave = (g[cost,view,p] for p in ('retry','exit'))
            if leave['reason']!='exit' and leave['digest']!=retry['digest']:
                raise ValueError('changed continuation')
        if raw:
            audit_archive(raw,name,expected[name][0],g,cfg)
    return groups


def pair(a,b):
    ok,ref = b['reason']=='ok',a['reason']=='ok'
    both = ok and ref
    return dict(completed=ok,win=ok and not ref,loss=ref and not ok,both=both,
                load=b['reason']=='load',timeout=b['reason']=='timeout',exit=b['reason']=='exit',
                other=b['reason'] in ('geometry','unseated','unstable'),
                retreat=b['sample']=='2280',revisit=bool(b['sample']),
                corrected=any(float(b[k])!=0 for k in ('dx','dy','turn')),
                delta_ns=float(b['impulse_ns'])-float(a['impulse_ns']) if both else '',
                delta_ms=int(b['time_ms'])-int(a['time_ms']) if both else '')


def summarize(groups):
    pairs,bins = [],defaultdict(list)
    for g in groups.values():
        for (cost,view,policy),r in g.items():
            for ref in (('once','retry') if policy=='exit' else ('once',)):
                a = g[cost,view,ref]
                row = {k:r[k] for k in ('parent','seed','shift','view','cost','policy','reason')}
                row.update(reference=ref,ref_reason=a['reason'],time_ms=int(r['time_ms']),
                           ref_ms=int(a['time_ms']),**pair(a,r))
                pairs.append(row)
                for seed in ('all',r['seed']):
                    for shift,v,t in [('all','all','all'),(r['shift'],'all','all'),
                                      ('all',view,'all'),('all','all',cost),
                                      ('all',view,cost),(r['shift'],view,cost)]:
                        bins[seed,shift,v,t,policy,ref].append(row)
    stats = []
    for key,part in bins.items():
        r = dict(zip(('seed','shift','view','cost','policy','reference'),key),n=len(part))
        for k in ('completed','win','loss','both','load','timeout','exit','other',
                  'retreat','revisit','corrected'):
            r[k] = sum(x[k] for x in part)
        if sum(r[k] for k in ('completed','load','timeout','exit','other'))!=r['n']:
            raise ValueError('unknown outcome')
        for k in ('delta_ms','delta_ns'):
            r[k] = mean(x[k] for x in part if x['both']) if r['both'] else ''
        r['mean_ms'] = mean(x['time_ms'] for x in part)
        r['win_ms'] = mean(x['time_ms'] for x in part if x['win']) if r['win'] else ''
        r['win_delta_ms'] = mean(x['time_ms']-x['ref_ms'] for x in part if x['win']) if r['win'] else ''
        stats.append(r)
    return {'pairs.csv':pairs,'summary.csv':stats}


if __name__=='__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--export')
    parser.add_argument('--raw',action='store_true')
    args = parser.parse_args()
    review_tables(args.export,args.raw,'yaw_sequence',OUT,PROTOCOL,read,summarize)
