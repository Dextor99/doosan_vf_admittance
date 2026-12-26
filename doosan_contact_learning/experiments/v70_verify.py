"""Read-only checks on the P0 branch archive, independent of the runner."""
import csv
import hashlib
from collections import Counter, defaultdict
from pathlib import Path

import numpy as np

from policy.v70_menu import GRID, margin

OUT = Path(__file__).resolve().parents[1]/'docs/V70/work/p0'


def check(ok, context):
    if not ok:
        raise ValueError(context)


def accepted(raw,tolerance=0.):
    release = len(raw)-150
    if release < 150 or len(raw)>6000 or not np.isfinite(raw).all():
        return False
    if np.any(raw[:release,14]) or not np.all(raw[release:,14]==1):
        return False
    if np.linalg.norm(raw[:,8:11],axis=1).max()>12 or np.linalg.norm(raw[:,11:14],axis=1).max()>.5:
        return False
    q = raw[-300:,:4]
    return (np.min(raw[-300:-150,10])>.1 and abs(q[:,2]).max()<=1
            and np.linalg.norm(q[150:,:3]-q[149,:3],axis=1).max()<=1
            and margin(q[:,[0,1,3]]).min()>=-tolerance)


def verify():
    groups = defaultdict(dict)
    counts = defaultdict(Counter)
    contrasts = defaultdict(Counter)
    with (OUT/'pairs.csv').open() as stream:
        for r in csv.DictReader(stream):
            group = groups[int(r['parent'])]
            check(r['method'] not in group,r)
            group[r['method']] = r
    check(set(groups)==set(range(32))-{16,17,24,25},'parent coverage')
    for idx,group in groups.items():
        check(set(group)==set('A N V7 H R moment MN MV visual initial force last'.split()),idx)
        passed, traces = {}, {}
        with np.load(OUT/f'p{idx}.npz') as data:
            fork = int(group['A']['fork'])
            prefix = data[group['A']['digest']][:fork]
            check(np.max(np.linalg.norm(prefix[:,8:11],axis=1))>.2,idx)
            w = prefix[-2,8:14].copy()
            if group['A']['stress']=='True':
                rng = np.random.default_rng(72000+idx)
                noise = np.zeros(6)
                for _ in range(fork//10):
                    noise = .9*noise+.43589*rng.normal(size=6)
                w += (noise+(fork-1)/3000)*np.array([.05]*3+[.001]*3)
            np.testing.assert_allclose(w,data['observed_w'],atol=1e-12)
            bias = data['estimate']-data['origin'][[0,1,3]]
            np.testing.assert_allclose(abs(bias),[1,0,np.radians(2)])
            for method,r in group.items():
                raw = data[r['digest']]
                check(int(r['fork'])==fork and int(r['arrival'])<=fork and
                      int(r['arrival'])==int(r['sample'])+20 and float(r['fz'])==w[2],r)
                check(hashlib.sha256(raw.tobytes()).hexdigest()==r['digest'] and
                      len(raw)==int(r['ms']) and np.array_equal(raw[:fork],prefix),r)
                check(np.isfinite(raw).all() and raw.shape[1]==15,r)
                released = np.flatnonzero(raw[:,14])
                check(r['release']==(str(released[0]) if len(released) else ''),r)
                if len(released):
                    check(fork<released[0],r)
                if method in ('N','MN','MV','V7'):
                    values = data['nominal' if method in ('N','MN') else 'worst']
                    check(values[int(r['goal'])]>=0 if r['goal'] else values.max()<0,r)
                if r['goal']:
                    j = int(r['goal'])
                    truth = GRID[j]+data['origin'][[0,1,3]]
                    check(margin(truth[None])[0]+1e-10>=data['worst'][j],r)
                passed[method] = bool(accepted(raw))
                check(passed[method]==(r['reason']=='ok'),r)
                traces[method] = raw
                counts[method][r['reason']] += 1
                if passed[method]:
                    counts[method]['stress' if r['stress']=='True' else 'clean'] += 1
            for a,b in [('visual','A'),('A','moment'),('A','N'),('A','V7'),('moment','MN'),
                        ('moment','MV'),('MN','MV'),('H','V7'),('R','A')]:
                c = contrasts[a+'->'+b]
                u,v = traces[a],traces[b]
                n = min(len(u),len(v))
                for name,cols in [('command',[4,5,7]),('motion',[0,1,3])]:
                    c[name] += int(np.any(abs(u[fork:n,cols]-v[fork:n,cols])>1e-9))
                if passed[a]!=passed[b]:
                    c['gain' if passed[b] else 'loss'] += 1
                    print(idx,a,b,passed[a],passed[b])
    for k,v in {**counts,**contrasts}.items():
        print(k,dict(v))


def verify_edge():
    edge = OUT/'edge'
    groups = defaultdict(dict)
    with (edge/'pairs.csv').open() as stream:
        for row in csv.DictReader(stream):
            key = int(row['parent']),int(row['bias'])
            check(row['method'] not in groups[key],key)
            groups[key][row['method']] = row
    check(set(groups)=={(i,k) for i in range(16) for k in range(8)},'edge coverage')
    result = defaultdict(Counter)
    for (i,k),group in groups.items():
        check(set(group)==set('A N V7 visual moment MN MV'.split()),(i,k))
        with np.load(edge/f'p{i}.npz') as f:
            fork = int(group['A']['fork'])
            prefix = f[group['A']['digest']][:fork]
            bias = f['biases'][k]
            estimate = f['origin'][[0,1,3]]+bias
            scenarios = estimate+np.vstack((np.zeros(3),f['biases']))
            for method,r in group.items():
                raw = f[r['digest']]
                check(np.array_equal(raw[:fork],prefix) and np.isfinite(raw).all(),r)
                check(hashlib.sha256(raw.tobytes()).hexdigest()==r['digest'],r)
                check(int(r['contact'])<int(r['trigger'])<int(r['sample'])==fork-20,r)
                check(np.linalg.norm(prefix[:int(r['trigger']),8:11],axis=1).max()>.2,r)
                goal = GRID[int(r['goal'])]
                values = margin(scenarios+goal)
                np.testing.assert_allclose([values[0],values.min()],[float(r['nominal']),float(r['worst'])],atol=1e-10)
                check(method not in ('V7','MV') or values.min()>=0,r)
                check(accepted(raw)==(r['reason']=='ok'),r)
                result[method]['strict'] += int(accepted(raw))
                result[method]['1um'] += int(accepted(raw,.001))
                result[method]['changed_vs_A'] += int(r['digest']!=group['A']['digest'])
                result[method]['gain'] += int(accepted(raw) and group['A']['reason']!='ok')
                result[method]['loss'] += int(not accepted(raw) and group['A']['reason']=='ok')
    with np.load(edge/'sensitivity.npz') as f, (edge/'sensitivity.csv').open() as stream:
        rows = list(csv.DictReader(stream))
        check(len(rows)==len(f.files)==72,'sensitivity coverage')
        for r in rows:
            method = r['method']
            raw = f[r['key']]
            check(accepted(raw)==(r['reason']=='ok'),r)
            if r['tau']=='5' and r['mu']=='0.18' and int(r['seed'])<74000:
                original = groups[int(r['parent']),int(r['theta'])][method]
                check(hashlib.sha256(raw.tobytes()).hexdigest()==original['digest'],r)
            result['sensitivity '+method]['strict'] += int(accepted(raw))
            result['sensitivity '+method]['1um'] += int(accepted(raw,.001))
    for k,v in result.items():
        print('edge',k,dict(v))


if __name__=='__main__':
    verify()
    verify_edge()
