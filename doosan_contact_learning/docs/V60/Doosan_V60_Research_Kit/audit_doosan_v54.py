#!/usr/bin/env python3
"""Read-only input audit of the D-slot yaw_sequence experiment at c54b0d2.

Python 3.9+, numpy. Never imports the project or controls a device.
Only writes to a newly created --out directory. Run --self-test first.
"""
import argparse
import csv
import hashlib
import itertools
import json
import math
import platform
from collections import defaultdict
from pathlib import Path

import numpy as np

VIEWS = ('none', 'xy', 'yaw', 'both')
COSTS = (60, 240)
METHODS = ('once', 'look', 'retry', 'exit')
KEYS = set(itertools.product(COSTS, VIEWS, METHODS))
FIELDS = {'parent', 'seed', 'block', 'yaw_deg', 'mu', 'shift', 'cost', 'view',
          'policy', 'prefix', 'digest', 'time_ms', 'end_ms', 'reason'}
RAD = math.pi / 180


def table(path, items):
    with path.open('w', encoding='utf-8-sig', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(items[0]))
        w.writeheader()
        w.writerows(items)


def read_rows(path):
    groups = defaultdict(dict)
    with path.open(encoding='utf-8-sig', newline='') as f:
        rd = csv.DictReader(f)
        if not FIELDS.issubset(rd.fieldnames or []):
            raise ValueError('Missing columns: ' + str(FIELDS - set(rd.fieldnames or [])))
        for r in rd:
            name = r['parent']
            key = int(r['cost']), r['view'], r['policy']
            if key in groups[name] or key not in KEYS:
                raise ValueError(f'Duplicate or invalid condition: {name} {key}')
            if name != Path(name).name or not name:
                raise ValueError('Invalid parent name')
            if r['reason'] not in ('load', 'timeout', 'exit', 'geometry', 'unseated', 'unstable', 'ok'):
                raise ValueError(f"Unknown reason {r['reason']}")
            groups[name][key] = r
    if len(groups) != 288:
        raise ValueError(f'Expected 288 parents, found {len(groups)}')
    combos = set()
    for name, g in groups.items():
        if set(g) != KEYS:
            raise ValueError(f'Incomplete conditions for {name}')
        meta = {(int(r['seed']), int(r['block']), int(r['yaw_deg']), float(r['mu']),
                 int(r['shift']), r['prefix']) for r in g.values()}
        if len(meta) != 1:
            raise ValueError(f'Inconsistent prefix or labels for {name}')
        combos.add(next(iter(meta))[:5])
        if len({r['digest'] for r in g.values() if r['policy'] == 'once'}) != 1:
            raise ValueError(f'Once trajectory differs by view or cost for {name}')
    expected = set(itertools.product([540621,540622],range(8),[-6,0,6],[.18,.30],[-1,0,1]))
    if combos != expected:
        raise ValueError('Design mismatch. Use only the registered V5.4 batch.')
    return groups


def excess(x, y, theta):
    """mm. Independent angular support of the 25 vertices at 60,70,...,300 degrees.
    Flat wall normal 0 degrees, 24 arc wall normals 65,75,...,295 degrees.
    """
    x, y, theta = np.broadcast_arrays(x, y, theta)
    normals = np.r_[0., np.arange(65., 300., 10.)] * RAD
    limits = np.r_[14.5, np.repeat(25*math.cos(5*RAD)+2, 24)]
    directions = np.mod(normals - theta[...,None], 2*math.pi)
    nearest = np.clip(np.rint(directions/(10*RAD)),6,30)*(10*RAD)
    distances = (x[...,None]*np.cos(normals) + y[...,None]*np.sin(normals)
                 + 25*np.cos(directions-nearest) - limits)
    return distances.max(axis=-1)


def check_trace(tr, r):
    if (tr.ndim != 2 or tr.shape[1] != 19 or len(tr) != int(r['time_ms'])
            or not (1400 <= len(tr) <= 3800) or not np.isfinite(tr).all()):
        raise ValueError('Unexpected trace for ' + r['parent'])
    for array, col in [(tr, 'digest'), (tr[:1400], 'prefix')]:
        if hashlib.sha256(array.tobytes()).hexdigest() != r[col]:
            raise ValueError(f"{r['parent']} {col} mismatch")
    active = tr[:,2] < -.001
    a = (int(r['block'])+.5)*math.pi/4
    x = tr[:,0]*1000 + 3*math.cos(a)
    y = tr[:,1]*1000 + 3*math.sin(a)
    theta = tr[:,3] + int(r['yaw_deg'])*RAD
    largest = float(excess(x[active],y[active],theta[active]).max()) if active.any() else None
    end = int(r['end_ms'])
    good = (tr[:,2] <= -.009) & (np.hypot(x,y) <= 2.)
    held = bool(end and len(tr)>=end+150 and good[end:end+150].all())
    free = bool(end and len(tr)==end+300 and np.all(tr[-150:,15]) and good[-150:].all())
    # Preserve original stops. This sensitivity check changes only the geometry.
    complete = r['reason'] not in ('load','timeout','exit') and held and free
    old = bool(complete and largest is not None and largest<=1.)
    strict = bool(complete and largest is not None and largest<=1e-9)
    return dict(peak_excess_mm=largest, final_yaw_deg=math.degrees(theta[-1]),
                final_radius_mm=float(np.hypot(x[-1],y[-1])), legacy_check=int(old),
                strict_ok=int(strict), last_frame_at_limit=int(len(tr)==3800),
                release_window_at_limit=int(len(tr)==3800 and free and held))


def summarize(details, raw):
    lookup = {(r['parent'],r['cost'],r['view'],r['policy']):r for r in details}
    out = []
    for field in (['recorded_ok','strict_ok'] if raw else ['recorded_ok']):
        for cost, method in itertools.product(COSTS,METHODS):
            rows = [r for r in details if r['cost']==cost and r['policy']==method]
            base = [lookup[(r['parent'],cost,r['view'],'once')] for r in rows]
            ok = sum(r[field] for r in rows)
            out.append(dict(endpoint=field, cost_ms=cost, policy=method, n=len(rows),
                completed=ok, rate=ok/len(rows),
                rescued_vs_once=sum(r[field]>b[field] for r,b in zip(rows,base)),
                lost_vs_once=sum(r[field]<b[field] for r,b in zip(rows,base)),
                old_success_lost=sum(r['recorded_ok']>r[field] for r in rows),
                original_load=sum(r['reason']=='load' for r in rows),
                original_timeout=sum(r['reason']=='timeout' for r in rows),
                original_exit=sum(r['reason']=='exit' for r in rows)))
    return out


def audit(path, archive, out):
    groups = read_rows(path)
    details = []
    for name, g in groups.items():
        cache = {}
        if archive:
            with np.load(archive/(name+'.npz'), allow_pickle=False) as data:
                for r in g.values():
                    k = r['digest'],r['end_ms'],r['reason'],r['time_ms']
                    if k not in cache:
                        cache[k] = check_trace(data[r['digest']],r)
        for (cost,view,method),r in g.items():
            d = {k:r[k] for k in sorted(FIELDS)}
            d.update(cost=cost,recorded_ok=int(r['reason']=='ok'))
            if archive:
                d.update(cache[r['digest'],r['end_ms'],r['reason'],r['time_ms']])
                d['score_mismatch'] = int(d['legacy_check'] != d['recorded_ok'])
            details.append(d)
    mismatch = sum(d.get('score_mismatch',0) for d in details) if archive else None
    meta = dict(source=str(path), sha256=hashlib.sha256(path.read_bytes()).hexdigest(),
                archive=str(archive) if archive else None, parents=len(groups), rows=len(details),
                unique_digests=len({r['digest'] for r in details}), python=platform.python_version(),
                numpy=np.__version__, original_success_mismatches=mismatch,
                scope='development only, same stops, fixed V5.4 D-slot, no dynamics replay',
                status='check_mismatches' if mismatch else ('geometry_checked' if archive else 'table_only'))
    out.mkdir(parents=True, exist_ok=False)
    table(out/'conditions.csv',details)
    table(out/'summary.csv',summarize(details,bool(archive)))
    (out/'audit.json').write_text(json.dumps(meta,ensure_ascii=False,indent=2),encoding='utf8')
    print(json.dumps(meta,ensure_ascii=False,indent=2))
    if mismatch:
        raise SystemExit('Resolve score mismatches before interpreting sensitivity.')


def self_test():
    # Compare angular support to explicit transformed vertices on independent random cases.
    rng = np.random.default_rng(310)
    x,y,theta = rng.uniform(-4,4,(3,200))
    a = np.linspace(math.pi/3,5*math.pi/3,25)
    p = 25*np.column_stack([np.cos(a),np.sin(a)])
    edges = np.roll(p,-1,axis=0)-p
    normals = np.column_stack([edges[:,1],-edges[:,0]])
    normals /= np.linalg.norm(normals,axis=1)[:,None]
    b = (p@normals.T).max(axis=0)+2
    ref = []
    for u,v,t in zip(x,y,theta):
        c,s = math.cos(t),math.sin(t)
        z = p @ np.array([[c,s],[-s,c]]) + [u,v]
        ref.append(float((z@normals.T-b).max()))
    np.testing.assert_allclose(excess(x,y,theta),ref,atol=1e-10,rtol=0)
    np.testing.assert_allclose(excess(0,0,6*RAD),.1946313073,atol=1e-9)
    for deg,legacy,strict in [(0,1,1),(6,1,0),(9,0,0)]:
        tr = np.zeros((3000,19))
        tr[:,0:2] = -.003*np.array([math.cos(math.pi/8),math.sin(math.pi/8)])
        tr[2700:,2] = -.010
        tr[2850:,15] = 1
        tr[:,3] = deg*RAD
        r = dict(parent='test',block='0',yaw_deg='0',time_ms='3000',end_ms='2700',
                 reason='ok',prefix=hashlib.sha256(tr[:1400].tobytes()).hexdigest(),
                 digest=hashlib.sha256(tr.tobytes()).hexdigest())
        d=check_trace(tr,r)
        if (d['legacy_check'],d['strict_ok']) != (legacy,strict):
            raise RuntimeError('synthetic scoring mismatch')
    print('PASS: 200 random poses, 6-degree reference, three synthetic release traces.')


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--self-test',action='store_true')
    p.add_argument('--episodes',type=Path,default=Path('docs/evidence/sequence/episodes.csv'))
    p.add_argument('--archive',type=Path,help='Directory with per-parent NPZ files')
    p.add_argument('--out',type=Path,help='New output directory. Existing directories are never overwritten.')
    args=p.parse_args()
    if args.self_test:
        self_test()
    elif args.out:
        audit(args.episodes,args.archive,args.out)
    else:
        p.error('Choose --self-test or --out NEW_DIRECTORY')
