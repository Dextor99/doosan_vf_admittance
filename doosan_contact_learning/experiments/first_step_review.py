"""Recompute paired first-step tables from archived development episodes."""
import argparse
import csv
import json
from collections import defaultdict
from hashlib import sha256
from statistics import mean
import numpy as np
from contact_sim.paired_v54 import direction, forced_axis
from .peg_first_step import CFG, ROOT, PROTOCOL, ACTIONS, CHANNELS, parents, save

OUT = ROOT/'docs/evidence/first_step'


def rules(v):
    gate = direction(v[None,:],'moment').any()
    return dict(gate4=4 if gate else 0, gate2=2 if gate else 0,
                adaptive=(4 if np.linalg.norm(v[:2]) < .45 else 2) if gate else 0)


def stopped(r):
    return r['reason'] in ('load','timeout')


def rank(r):
    return (not r['ok'], stopped(r), r['impulse_ns'], r['time_s'], r['mm'])


def read(path, raw=None):
    expected = {c['parent']:c for c in parents(json.loads(CFG.read_bytes()))}
    groups = defaultdict(dict)
    with path.open() as f:
        for r in csv.DictReader(f):
            name,mm = r['parent'],int(r['mm'])
            group = groups[name]
            if mm in group or r['method'] != ACTIONS[mm] or any(
                    r[k]!=str(val) for k,val in expected[name].items()):
                raise ValueError(name)
            for key in ('impulse_ns','time_s','move_x','move_y',*CHANNELS):
                r[key] = float(r[key])
                if not np.isfinite(r[key]):
                    raise ValueError(key)
            r.update(mm=mm,ok=r['completed']=='True')
            if (r['completed'] != str(r['reason']=='ok') or
                    not np.isclose(np.hypot(r['move_x'],r['move_y']),mm) or
                    float(r['arrival_ms']) >= float(r['decision_ms'])):
                raise ValueError(name)
            v = np.array([r[k] for k in CHANNELS])
            np.testing.assert_allclose([r['move_x'],r['move_y']],mm*forced_axis(v),atol=1e-12)
            if raw:
                with np.load(raw/name/f'{mm}.npz') as archive:
                    tr = archive['trace']
                if (sha256(tr.tobytes()).hexdigest()!=r['digest'] or
                        sha256(tr[:620].tobytes()).hexdigest()!=r['prefix']):
                    raise ValueError(name)
                if tr[619,20] != float(r['arrival_ms']) or float(r['decision_ms']) != 620:
                    raise ValueError('decision timing')
                np.testing.assert_array_equal(tr[619,12:18]-tr[10:110:5,12:18].mean(axis=0),
                                              [r[k] for k in CHANNELS])
                np.testing.assert_allclose([len(tr)*.001,np.linalg.norm(tr[:,6:9],axis=1).sum()*.001],
                                           [r['time_s'],r['impulse_ns']],rtol=1e-12)
            group[mm] = r
    if groups.keys() != expected.keys():
        raise ValueError('parent coverage')
    for name,g in groups.items():
        if g.keys()!=ACTIONS.keys() or len({tuple(r[k] for k in ('prefix',*CHANNELS))
                                           for r in g.values()})!=1:
            raise ValueError(name)
    return groups


def exploratory(v):
    """Post-hoc weak axial contact rule, separate from the registered comparisons."""
    return 2 if .5 <= v[2] < 1 else rules(v)['gate4']


def summarize(groups, posthoc=False):
    bins = defaultdict(list)
    choices = []
    for name,g in groups.items():
        r = g[0]
        methods = dict(hold=0,step2=2,step4=4,**rules(np.array([r[k] for k in CHANNELS])),
                       oracle=min(g,key=lambda k:rank(g[k])))
        if posthoc:
            methods['weak2'] = exploratory(np.array([r[k] for k in CHANNELS]))
        choices.append(dict(parent=name,**methods))
        for method,mm in methods.items():
            if posthoc and method != 'weak2':
                continue
            for camera,shift in [('all','all'),(r['camera_mm'],'all'),(r['camera_mm'],r['shift_mm'])]:
                bins[r['variant'],camera,shift,method].append((g[mm],g[methods['gate4']]))
    rows = []
    for (seed,camera,shift,method),pairs in bins.items():
        both = [(a,b) for a,b in pairs if a['ok'] and b['ok']]
        done = sum(a['ok'] for a,b in pairs)
        rows.append(dict(seed=seed,camera_mm=camera,shift_mm=shift,method=method,n=len(pairs),
                         completed=done,truncated=sum(stopped(a) for a,b in pairs),
                         wins=done-len(both),losses=sum(b['ok'] for a,b in pairs)-len(both),
                         both=len(both),
                         **{k:mean(a[k] for a,b in pairs) for k in ('impulse_ns','time_s')},
                         **{'delta_'+k:mean(a[k]-b[k] for a,b in both) if both else ''
                            for k in ('impulse_ns','time_s')}))
    return choices,rows


def review(export=None,raw=False):
    if export:
        root = ROOT/'outputs/peg_first_step'/export
        manifest = json.loads((root/'manifest.json').read_bytes())
        if manifest['status']!='completed' or manifest['run_id']!=export:
            raise ValueError('incomplete run')
        for name,source in [('config.json',CFG),('protocol.md',PROTOCOL)]:
            if (root/name).read_bytes()!=source.read_bytes():
                raise ValueError(name)
        path = root/'episodes.csv'
        index = dict(run=export,sha256=manifest['artifact_sha256']['episodes.csv'])
    else:
        index = json.loads((OUT/'index.json').read_bytes())
        root = ROOT/'outputs/peg_first_step'/index['run']
        path = OUT/'episodes.csv'
    if sha256(path.read_bytes()).hexdigest()!=index['sha256']:
        raise ValueError('episodes changed')
    groups = read(path,root if raw or export else None)
    choices,rows = summarize(groups)
    _,weak = summarize(groups,posthoc=True)
    if export:
        OUT.mkdir(exist_ok=True)
        (OUT/'episodes.csv').write_bytes(path.read_bytes())
        (OUT/'index.json').write_text(json.dumps(index,indent=2)+'\n')
    for name,table in [('choices.csv',choices),('summary.csv',rows),('posthoc.csv',weak)]:
        if export:
            save(OUT/name,table)
        with (OUT/name).open() as f:
            if list(csv.DictReader(f)) != [{k:str(v) for k,v in r.items()} for r in table]:
                raise ValueError(name)
    print(len(groups),'parents',len(rows),'summary rows verified')


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--export')
    parser.add_argument('--raw',action='store_true')
    review(**vars(parser.parse_args()))
