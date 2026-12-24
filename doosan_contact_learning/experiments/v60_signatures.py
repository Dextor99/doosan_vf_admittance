"""Read archived probe samples only. Offline oracle diagnostics, no robot interface."""
import csv
import itertools
import json
import sys
from pathlib import Path
import numpy as np


def extract():
    from experiments.yaw_sequence import design, identity, observe, errors
    cfg = json.loads(Path('configs/peg_factorial.json').read_text())
    base = Path('docs/evidence/sequence')
    archive = Path('outputs/yaw_sequence')/json.loads((base/'index.json').read_text())['run']
    with (base/'episodes.csv').open() as f:
        rows = {r['parent']:r for r in csv.DictReader(f)
                if (r['policy'],r['cost'],r['view']) == ('retry','60','none')}
    groups = []
    for c in design(cfg):
        group = []
        for shift in (-1,0,1):
            name = identity(c,shift)
            r = rows[name]
            with np.load(archive/(name+'.npz'),allow_pickle=False) as data:
                a = data[r['digest']]
            if len(a)<1800 or (len(a)==1800 and r['reason']=='load'):
                group.append(dict(name=name, stopped=True))
                continue
            v = observe(a[1120],c,errors(c)[0])
            # Pre-step pose. Privileged, used only to label nominal post-probe geometry.
            x,y = 1000*a[1799,:2]+[c['error_x'],c['error_y']]
            moment = a[1770:1790:5,11:14].mean(axis=0)
            group.append(dict(name=name, v=v.tolist(), m=moment.tolist(),
                              state=[x,y,np.degrees(a[1799,3])+c['yaw_deg'],0]))
        groups.append(group)
    return groups


def compare(groups, root):
    from experiments.v60_static import reference
    shape = list(map(np.array,json.loads((root/'shape.json').read_text())))
    rows = []
    for group in groups:
        if any('stopped' in r for r in group):
            continue
        if np.ptp([r['v'] for r in group],axis=0).max()>1e-10:
            raise ValueError('first image differs')
        for size in (1,2,3):
            for sub in itertools.combinations(group,size):
                states = [r['state'] for r in sub]
                cost = min(reference(shape,states,phi) for phi in (0,-6,6))
                radius = np.ptp([r['m'] for r in sub],axis=0).max()/2
                rows.append((','.join(r['name'] for r in sub),size,radius,cost))
    with (root/'probe_groups.csv').open('x',newline='') as f:
        w = csv.writer(f)
        w.writerow(['members','size','moment_box_radius_nm','proxy_beta'])
        w.writerows(rows)
    print('families, complete, stopped parents',len(groups),len(rows)//7,
          sum('stopped' in r for g in groups for r in g))
    gaps = [rows[i+6][3]-max(b for _,_,r,b in rows[i:i+7] if r == 0)
            for i in range(0,len(rows),7)]
    print("different moments, gap above 1e-7, largest gap",
          sum(r>0 for _,size,r,_ in rows if size==3), sum(x>1e-7 for x in gaps), max(gaps,default=None))
    for budget in (1.2,1.3,1.32,3.,10.):
        # V constant within each triple. Positive radius needed for M to help.
        cutoffs = [min((r for _,_,r,b in rows[i:i+7] if b>budget),default=np.inf)
                   for i in range(0,len(rows),7)]
        positive = [x for x in cutoffs if 0<x<np.inf]
        print('budget, blind feasible, separable, impossible, positive range',
              budget,cutoffs.count(np.inf),len(positive),cutoffs.count(0),
              (min(positive),max(positive)) if positive else None)


if __name__ == '__main__':
    command, directory = sys.argv[1:]
    root = Path(directory)
    path = root/'probe.json'
    if command == 'extract':
        with path.open('x') as f:
            json.dump(extract(),f,allow_nan=False)
    elif command == 'compare':
        compare(json.loads(path.read_text()), root)
    else:
        raise SystemExit('expected extract or compare')
