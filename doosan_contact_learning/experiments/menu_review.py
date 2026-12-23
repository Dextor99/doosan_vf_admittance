"""Audit full peg menu, review case coverage, paired gains and numerical sensitivity."""
import argparse
import csv
from collections import defaultdict
from hashlib import sha256
import json
from statistics import mean

import numpy as np

from contact_sim.paired_v54 import direction
from .direction_review import OBS, audit_menu, verify_trace
from .peg_menu import ACTIONS, ROOT, CFG, PROTOCOL, CASES, previous, grid, save
from .menu_numeric import OUT, match, summarize as numeric_summary

HISTORY = ('original','fresh','confirm')


def visible(frames):
    if not direction(frames,'history').any():
        return dict.fromkeys(('baseline','short','adaptive','last'),'vision')
    return dict(baseline='mean4',short='mean2',
                adaptive='mean2' if np.linalg.norm(frames.mean(axis=0)[:2])>=.45 else 'mean4',
                last='forced4' if direction(frames,'moment').any() else 'mean4')


def classify(group,frames):
    policies = visible(frames)
    success = [k for k in ACTIONS if group[k]['reason']=='ok']
    allowed = {'vision',*policies.values()}
    main = [k for k in success if k!='forced4']
    return dict(**policies,success=' '.join(success),main=len(main),full=len(success),
                gated_main=bool(allowed.intersection(main)),gated_full=bool(allowed.intersection(success)))


def load_csv(path):
    with path.open(encoding='utf-8-sig') as f:
        return list(csv.DictReader(f))


def read(path,raw):
    cfg = json.loads(CFG.read_bytes())
    expected = {c['parent']:c for c in grid(cfg)}
    reviewed = {r['parent']:r for r in load_csv(CASES)}
    old = previous()
    pairs,groups,failures = [],{},[]
    baseline = {r['parent']:r for r in load_csv(ROOT/'docs/evidence/trigger/pairs.csv') if r['rule']=='mean'}
    if len(reviewed)!=14 or len(baseline)!=4800:
        raise ValueError('historical coverage')
    with path.open() as f:
        rows = csv.DictReader(f)
        for r in rows:
            name = r['parent']
            g = groups.setdefault(name,{})
            if r['method'] in g:
                raise ValueError('duplicate')
            g[r['method']] = r
    if groups.keys()!=expected.keys():
        raise ValueError('coverage')
    for name,g in groups.items():
        c = expected[name]
        cached = {k:v[1] for k,v in old.get(name,{}).items()}
        audit_menu(g,c,cached,None,lambda _:dict(zip(ACTIONS,ACTIONS)))
        frames = np.array([float(g['vision'][k]) for k in OBS]).reshape(4,6)
        p = classify(g,frames)
        a = g[p['baseline']]
        if c['batch'] in HISTORY:
            if a['method']!=baseline[name]['method'] or a['reason']!=baseline[name]['reason']:
                raise ValueError('baseline changed')
            if (name in reviewed)!=(a['reason']!='ok'):
                raise ValueError('failure coverage')
        if name in reviewed:
            ref = reviewed[name]
            if any(a[k]!=ref[k] for k in ('prefix','seed','geometry','method','batch','delay_ms','noise','reason')):
                raise ValueError(name)
            for m in ACTIONS:
                observed = cached[m]['reason'] if m in cached else 'unobserved'
                if observed!=ref[m]:
                    raise ValueError((name,m,observed))
        for m,r in g.items():
            if r['reused']!=str(m in cached):
                raise ValueError('reuse')
            for k in ('depth_mm','progress_mm','peak_n'):
                r[k] = float(r[k])
                if not np.isfinite(r[k]):
                    raise ValueError(k)
        if raw:
            with np.load(raw/(name+'.npz')) as data:
                if set(data.files)!=set(ACTIONS):
                    raise ValueError(name)
                for m,r in g.items():
                    tr = data[m]
                    verify_trace(tr,r,frames)
                    np.testing.assert_allclose([r['peak_n'],r['depth_mm'],r['progress_mm']],
                        [np.linalg.norm(tr[:,6:9],axis=1).max(),-tr[-1,2],-tr[:,2].min()],rtol=1e-12)
        mount = name.split('_')[-1] if c['batch'] in ('novel','colored') else str(c['mount_mm'])
        row = dict(parent=name,batch=c['batch'],camera_mm=c['camera_mm'],mount=mount,
                   **p,**{m+'_reason':r['reason'] for m,r in g.items()})
        pairs.append(row)
        if a['reason']!='ok':
            for m in ACTIONS:
                r = g[m]
                failures.append(dict(parent=name,batch=c['batch'],baseline=a['method'],method=m,
                    reviewed=name in reviewed,success=p['success'],**{k:r[k] for k in
                    ('reason','peak_n','impulse_ns','time_s','depth_mm','progress_mm','reused')}))
    return groups,pairs,failures


def tables(groups,pairs):
    bins = defaultdict(list)
    for p in pairs:
        bins[p['batch'],'all'].append(p)
        if p['batch'] in HISTORY:
            bins['history','all'].append(p)
        if p['batch'] in ('novel','colored'):
            bins[p['batch'],p['mount']].append(p)
    coverage,summary = [],[]
    for (batch,mount),part in bins.items():
        for menu,size in [('main',3),('full',4)]:
            counts = [p[menu] for p in part]
            coverage.append(dict(batch=batch,mount=mount,menu=menu,n=len(part),
                zero=counts.count(0),one=counts.count(1),multiple=sum(x>=2 for x in counts),
                all_ok=counts.count(size),mixed=sum(0<x<size for x in counts),
                oracle=sum(x>0 for x in counts),gated_oracle=sum(p['gated_'+menu] for p in part)))
        for policy in ('baseline','short','adaptive','last',*ACTIONS):
            tests = [(groups[p['parent']][p['baseline']],groups[p['parent']][p.get(policy,policy)])
                     for p in part]
            both = [(a,b) for a,b in tests if a['reason']==b['reason']=='ok']
            wins = sum(a['reason']!='ok' and b['reason']=='ok' for a,b in tests)
            lost = [a for a,b in tests if a['reason']=='ok' and b['reason']!='ok']
            summary.append(dict(batch=batch,mount=mount,policy=policy,n=len(part),completed=len(both)+wins,
                stops=sum(b['reason'] in ('load','timeout') for a,b in tests),
                wins=wins,losses=len(lost),small_losses=sum(int(a['camera_mm'])<=1 for a in lost),
                both=len(both),progress_mm=mean(b['progress_mm'] for a,b in tests),
                **{'delta_'+k:mean(b[k]-a[k] for a,b in both) if both else ''
                   for k in ('peak_n','impulse_ns','time_s')}))
    return {'coverage.csv':coverage,'summary.csv':summary}


def check_numeric(rows,raw):
    index = {(n,role):(c,r) for n,role,c,r in match(json.loads(CFG.read_bytes()))}
    if len(rows)!=140 or len(index)!=28:
        raise ValueError('matching')
    for r in rows:
        c,base = index[r['match'],r['role']]
        if any(r[k]!=base[k] for k in ('parent','method','move_x','move_y')):
            raise ValueError('changed action')
        if r['variant']=='original' and r['digest']!=base['digest']:
            raise ValueError('changed original')
        if raw:
            with np.load(raw/r['match']/r['role']/(r['variant']+'.npz')) as data:
                tr = data['trace']
            if sha256(tr.tobytes()).hexdigest()!=r['digest']:
                raise ValueError('numeric digest')
            f = np.linalg.norm(tr[:,6:9],axis=1)
            k = round(5/float(r['dt_ms']))
            np.testing.assert_allclose([f.max(),np.convolve(f,np.ones(k)/k,'valid').max()],
                                       [float(r['peak_n']),float(r['mean5_n'])],rtol=1e-12)
    return numeric_summary(rows)


def strict_pairs(rows):
    methods = {r['match']:r['method'] for r in rows if r['role']=='stop'}
    excluded = {r['match'] for r in rows if r['method']!=methods[r['match']]}
    if excluded!={'54061300_77_1_30_stress'}:
        raise ValueError('unexpected control relaxation')
    groups = defaultdict(list)
    for r in rows:
        if r['match'] not in excluded:
            groups[r['role'],r['variant']].append(r)
    return [dict(role=role,variant=variant,n=len(group),
                 completed=sum(r['reason']=='ok' for r in group),
                 load=sum(r['reason']=='load' for r in group),
                 flips=sum(r['flip']=='True' for r in group))
            for (role,variant),group in groups.items()]


def review(export=None,raw=False):
    index = {} if export else json.loads((OUT/'index.json').read_bytes())
    files = [('peg_menu','episodes.csv'),('menu_numeric','numeric.csv')]
    roots,paths = [],[]
    for i,(stage,file) in enumerate(files):
        run = export[i] if export else index[stage]['run']
        root = ROOT/'outputs'/stage/run
        if export:
            m = json.loads((root/'manifest.json').read_bytes())
            if m['status']!='completed' or m['run_id']!=run or (root/'config.json').read_bytes()!=CFG.read_bytes():
                raise ValueError(stage)
            if (root/(PROTOCOL.name if not i else 'protocol.md')).read_bytes()!=PROTOCOL.read_bytes():
                raise ValueError('protocol')
            index[stage] = dict(run=run,sha256=m['artifact_sha256'][file])
        path = (root if export else OUT)/file
        if sha256(path.read_bytes()).hexdigest()!=index[stage]['sha256']:
            raise ValueError(file)
        roots.append(root if raw or export else None)
        paths.append(path)
    groups,pairs,failures = read(paths[0],roots[0])
    result = tables(groups,pairs)
    result.update({'pairs.csv':pairs,'failures.csv':failures,
                   'reviewed14.csv':[r for r in failures if r['reviewed']],
                   'strict_numeric.csv':strict_pairs(load_csv(paths[1])),
                   'numeric_summary.csv':check_numeric(load_csv(paths[1]),roots[1])})
    if export:
        OUT.mkdir(exist_ok=True)
        for path in paths:
            (OUT/path.name).write_bytes(path.read_bytes())
        (OUT/'index.json').write_text(json.dumps(index,indent=2)+'\n')
    for name,table in result.items():
        if export:
            save(OUT/name,table)
        if load_csv(OUT/name)!=[{k:str(v) for k,v in r.items()} for r in table]:
            raise ValueError(name)
    print(len(pairs),'parents',len(failures)//4,'baseline failures, 140 numerical runs verified')


if __name__=='__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--export',nargs=2)
    parser.add_argument('--raw',action='store_true')
    review(**vars(parser.parse_args()))
