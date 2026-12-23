"""Audit frozen weak-contact decisions and paired outcomes."""
import argparse
from collections import defaultdict
import csv
from hashlib import sha256
import json
from statistics import mean

import numpy as np

from contact_sim.paired_v54 import forced_axis
from .peg_weak import ACTIONS, CHANNELS, CFG, ROOT, PROTOCOL, choices, parents, save

OUT = ROOT/'docs/evidence/weak'
FACTORS = ('seed_group','mount_mm','delay_ms','noise','camera_mm')


def verify_trace(tr,r):
    delay = int(r['delay_ms'])
    sample = 615-delay
    if (sha256(tr.tobytes()).hexdigest()!=r['digest'] or
            sha256(tr[:620].tobytes()).hexdigest()!=r['prefix']):
        raise ValueError('trace mismatch')
    np.testing.assert_array_equal(tr[619,19:21],[sample,615])
    v = tr[619,12:18]-tr[delay:delay+100:5,12:18].mean(axis=0)
    np.testing.assert_array_equal(v,[r[k] for k in CHANNELS])
    force = np.linalg.norm(tr[:,6:9],axis=1)
    torque = np.linalg.norm(tr[:,9:12],axis=1)
    np.testing.assert_allclose([tr[sample,8],force[sample],force.sum()*.001,len(tr)*.001],
                               [r['true_fz'],r['true_force'],r['impulse_ns'],r['time_s']],
                               rtol=1e-12)
    load = (force>12)|(torque>.5)
    if load[:-1].any() or load[-1]!=(r['reason']=='load') or (
            len(tr)==6000 and not load[-1])!=(r['reason']=='timeout'):
        raise ValueError('stop mismatch')


def read(path,raw=None):
    grid = {c['parent']:c for c in parents(json.loads(CFG.read_bytes()))}
    groups = defaultdict(dict)
    with path.open() as f:
        for r in csv.DictReader(f):
            name,mm = r['parent'],int(r['mm'])
            c = grid[name]
            if (any(r[k]!=str(v) for k,v in c.items()) or mm in groups[name] or
                    r['method']!=ACTIONS[mm] or r['completed']!=str(r['reason']=='ok')):
                raise ValueError(name)
            for k in (*CHANNELS,'true_fz','true_force','impulse_ns','time_s','move_x','move_y'):
                r[k] = float(r[k])
                if not np.isfinite(r[k]):
                    raise ValueError(k)
            v = np.array([r[k] for k in CHANNELS])
            if (any(int(r[k])!=m for k,m in choices(v).items()) or
                    float(r['decision_ms'])!=620 or float(r['arrival_ms'])!=615 or
                    float(r['last_sample_ms'])!=615-c['delay_ms']):
                raise ValueError('decision mismatch')
            np.testing.assert_allclose([r['move_x'],r['move_y']],mm*forced_axis(v),atol=1e-12)
            if raw:
                with np.load(raw/(name+'.npz')) as data:
                    verify_trace(data[f'a{mm}'],r)
            groups[name][mm] = r
    if groups.keys()!=grid.keys():
        raise ValueError('parent coverage')
    pairs = []
    for name,g in groups.items():
        fields = ('prefix',*CHANNELS,'true_fz','true_force','gate4','weak2')
        if len({tuple(r[k] for k in fields) for r in g.values()})!=1:
            raise ValueError('fork mismatch')
        r = next(iter(g.values()))
        a,b = int(r['gate4']),int(r['weak2'])
        if g.keys()!={a,b}:
            raise ValueError('action coverage')
        pairs.append(compare(g[a],g[b]))
    return pairs


def compare(a,b):
    change = a['mm']!=b['mm']
    ok_a,ok_b = a['reason']=='ok',b['reason']=='ok'
    row = {k:a[k] for k in ('parent',*FACTORS,'gate4','weak2','fz','true_fz','true_force')}
    row.update(changed=change,false_trigger=change and not .5<=a['true_fz']<1,
               no_contact=change and a['true_force']==0,
               gate_ok=ok_a,weak_ok=ok_b,win=ok_b and not ok_a,loss=ok_a and not ok_b,
               both=ok_a and ok_b,neither=not ok_a and not ok_b)
    for label,r in [('gate',a),('weak',b)]:
        row[label+'_reason'] = r['reason']
        row[label+'_stop'] = r['reason'] in ('load','timeout')
        for k in ('impulse_ns','time_s'):
            row[label+'_'+k] = r[k]
    # Post-hoc geometry only. No hidden offset enters choices().
    error = np.array([float(b['error_x']),float(b['error_y'])])
    move = np.array([b['move_x'],b['move_y']])
    row['before_mm'] = np.linalg.norm(error)
    row['nominal_after_mm'] = np.linalg.norm(error+move)
    row['worse'] = row['nominal_after_mm'] > row['before_mm']+1e-10
    row['away'] = error@move > 1e-10
    return row


def summarize(pairs):
    bins = defaultdict(list)
    strata = [(), *((k,) for k in FACTORS), ('delay_ms','noise'),
              ('mount_mm','delay_ms','noise'), FACTORS[:-1], FACTORS]
    for r in pairs:
        for fields in strata:
            key = tuple(r[k] if k in fields else 'all' for k in FACTORS)
            bins[key].append(r)
    rows = []
    for key,group in bins.items():
        row = dict(zip(FACTORS,key),n=len(group))
        for k in ('changed','false_trigger','no_contact','gate_ok','weak_ok','win','loss',
                  'gate_stop','weak_stop','both','neither'):
            row[k] = sum(r[k] for r in group)
        both = [r for r in group if r['both']]
        changed = [r for r in both if r['changed']]
        row['changed_both'] = len(changed)
        for metric in ('impulse_ns','time_s'):
            a,b = 'gate_'+metric,'weak_'+metric
            for k in (a,b):
                row[k] = mean(r[k] for r in both) if both else ''
            for label,subset in [('delta_',both),('changed_delta_',changed)]:
                row[label+metric] = mean(r[b]-r[a] for r in subset) if subset else ''
        rows.append(row)
    return rows


def review(export=None,raw=False):
    if export:
        root = ROOT/'outputs/peg_weak'/export
        m = json.loads((root/'manifest.json').read_bytes())
        if m['status']!='completed' or m['run_id']!=export:
            raise ValueError('run mismatch')
        for file,src in [('protocol.md',PROTOCOL),('config.json',CFG)]:
            if (root/file).read_bytes()!=src.read_bytes():
                raise ValueError(file)
        index = dict(run=export,sha256=m['artifact_sha256']['episodes.csv'])
        path = root/'episodes.csv'
    else:
        index = json.loads((OUT/'index.json').read_bytes())
        root = ROOT/'outputs/peg_weak'/index['run']
        path = OUT/'episodes.csv'
    if sha256(path.read_bytes()).hexdigest()!=index['sha256']:
        raise ValueError('episode checksum')
    pairs = read(path,root if raw or export else None)
    rows = summarize(pairs)
    if export:
        OUT.mkdir(exist_ok=True)
        (OUT/'episodes.csv').write_bytes(path.read_bytes())
        (OUT/'index.json').write_text(json.dumps(index,indent=2)+'\n')
    for file,table in [('pairs.csv',pairs),('summary.csv',rows)]:
        if export:
            save(OUT/file,table)
        with (OUT/file).open() as f:
            if list(csv.DictReader(f))!=[{k:str(v) for k,v in r.items()} for r in table]:
                raise ValueError(file)
    print(len(pairs),'pairs',len(rows),'summary rows verified')


if __name__=='__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--export')
    parser.add_argument('--raw',action='store_true')
    review(**vars(parser.parse_args()))
