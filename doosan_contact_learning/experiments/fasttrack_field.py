"""Read-only validation of an unused pilot template. No driver imports."""
from collections import Counter
import csv
from itertools import permutations
import json
from pathlib import Path
import sys

DOCS = Path(__file__).resolve().parents[1]/'docs'


def validate(rows):
    if len(rows)!=36 or any(r['状态']!='未启动' or int(r['次序'])!=i
                            for i,r in enumerate(rows,1)):
        raise ValueError('expected an unstarted, ordered template')
    orders = Counter()
    subset = []
    for i in range(12):
        block = rows[3*i:3*i+3]
        if ([int(r['组内次序']) for r in block]!=[1,2,3]
                or {r['区组'] for r in block}!={f'P{i+1:02d}'}
                or len({r['误差层'] for r in block})!=1):
            raise ValueError('block mismatch')
        orders[block[0]['误差层'],''.join(r['方法编号'] for r in block)] += 1
        for j,r in enumerate([r for r in block if r['方法编号']!='C'],1):
            subset.append(dict(r,次序=len(subset)+1,组内次序=j))
    if orders!=Counter((s,''.join(p)) for s in ('低歧义','临界') for p in permutations('ABC')):
        raise ValueError('unbalanced sequence')
    return subset


def read(path):
    with path.open(encoding='utf-8-sig') as f:
        return list(csv.DictReader(f))


def write(path,rows):
    with path.open('x',newline='',encoding='utf-8-sig') as f:
        w = csv.DictWriter(f,fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)


def prepare(out):
    subset = validate(read(DOCS/'V60/Doosan_D_Pilot_36.csv'))
    channels = [r for r in read(DOCS/'fixture_measurements.csv') if r['task'] in ('placement','all')]
    if {c['channel'] for c in channels} != {'position','yaw','seat_gap','slip','clock',
                                            'wrist_force','wrist_moment'} or len(channels)!=7:
        raise ValueError('measurement list changed')
    out.mkdir(parents=True,exist_ok=False)
    write(out/'AB_24.csv',subset)
    write(out/'D_channels.csv',channels)
    print(json.dumps(dict(blocks=12,ABC=36,AB=len(subset),started=0,
                          verified=sum(bool(r['verified_resolution']) for r in channels))))


if __name__=='__main__':
    prepare(Path(sys.argv[1]))
