"""Replay the available information and the executed first target step."""
import csv
from collections import defaultdict

import numpy as np

from .v70_active import SCALE, OUT
from .v70_verify import check
from policy.v70_menu import rank, GRID


def main():
    with np.load(OUT/'active.npz') as f:
        g = f['model']
    output = []
    for folder in (OUT,OUT/'edge'):
        groups = defaultdict(dict)
        with (folder/'pairs.csv').open() as stream:
            for r in csv.DictReader(stream):
                groups[int(r['parent']),int(r.get('bias',-1))][r['method']] = r
        for (idx,k),group in groups.items():
            with np.load(folder/f'p{idx}.npz') as f:
                origin = f['origin']
                est = f['estimate'] if k<0 else origin[[0,1,3]]+f['biases'][k]
                fork = int(group['A']['fork'])
                raw = f[group['A']['digest']]
                lag = 3 if group['A']['stress']=='True' else 0
                pose = raw[fork-2,:4]-origin
                obs = raw[fork-2,8:14].copy()
                if lag:
                    rng = np.random.default_rng((72000 if k<0 else 73000)+idx)
                    noise = np.zeros(6)
                    for _ in range(fork//10):
                        noise = .9*noise+.43589*rng.normal(size=6)
                    obs += (noise+(fork-1)/3000)*np.array([.05]*3+[.001]*3)
                np.testing.assert_allclose(obs,f['observed_w'],atol=1e-12)
                selection,cost,_,worst = rank(pose,obs,est,g,SCALE)
                for method in ('A','N','V7','visual','moment','MN','MV'):
                    r = group[method]
                    j = selection[method]
                    check(j==int(r['goal']),r)
                    tr = f[r['digest']]
                    actual = tr[fork+lag,4:8]-origin-pose
                    expected = np.clip(np.r_[GRID[j,:2],34,GRID[j,2]]-pose,
                                       [-.45,-.45,-.65,-.015],[.45,.45,.65,.015])
                    np.testing.assert_allclose(actual,expected,atol=1e-12)
                a,v = selection['A'],selection['V7']
                check(cost[v]>=cost[a] and (worst[a]<0 or a==v),group)
                for method in ('R','V7','moment'):
                    if method not in group:
                        continue
                    other = f[group[method]['digest']]
                    n = min(len(raw),len(other))
                    delta = other[:n,4:8]-raw[:n,4:8]
                    diff = np.flatnonzero(np.max(abs(delta),axis=1)>1e-9)
                    output.append(dict(parent=idx,bias=k,method=method,fork=fork,
                                       first_ms=int(diff[0]) if len(diff) else None,
                                       delta=delta[diff[0]].tolist() if len(diff) else None,
                                       A_worst=worst[a],V7_worst=worst[v],V7_penalty=cost[v]-cost[a]))
    with (OUT/'decisions.csv').open('w') as f:
        writer = csv.DictWriter(f,fieldnames=list(output[0]))
        writer.writeheader()
        writer.writerows(output)


if __name__=='__main__':
    main()
