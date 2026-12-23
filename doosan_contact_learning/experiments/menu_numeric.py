"""Numerical endpoint checks on the 14 original stops and matched completions."""
from concurrent.futures import ProcessPoolExecutor
import csv
from hashlib import sha256
import json
import numpy as np
from .peg_menu import CFG, ROOT, PROTOCOL, CASES, Outer, grid, settings, record_run, save
from .peg_factorial import NUMERIC

OUT = ROOT/'docs/evidence/menu'


def match(cfg):
    cases = {c['parent']:c for c in grid(cfg)}
    with CASES.open(encoding='utf-8-sig') as f:
        failures = {r['parent']:r for r in csv.DictReader(f)}
    folder = ROOT/'docs/evidence/trigger'
    with (folder/'pairs.csv').open() as f:
        refs = {r['parent']:r for r in csv.DictReader(f) if r['rule']=='mean'}
    with (folder/'episodes.csv').open() as f:
        episodes = {r['parent']:r for r in csv.DictReader(f)
                    if r['method']==refs[r['parent']]['method']}
    if set(failures)!={n for n,r in episodes.items() if r['reason']!='ok'}:
        raise ValueError('reviewed failures differ')
    for name in failures:
        r = episodes[name]
        options = [n for n,v in episodes.items() if v['geometry']==r['geometry']
                   and v['method']==r['method'] and v['reason']=='ok']
        if not options and name=='54061300_77_1_30_stress':
            options = [n for n,v in episodes.items() if v['geometry']==r['geometry']
                       and v['method']=='mean4' and v['reason']=='ok']
        control = min(options,key=lambda n:(*(episodes[n][k]!=r[k] for k in
                      ('mount_mm','noise','delay_ms')),n))
        for role,n in [('stop',name),('control',control)]:
            yield name,role,cases[n],episodes[n]


def simulate(job):
    cfg,root,match_id,role,c,r = job
    axis = np.array([float(r['move_x']),float(r['move_y'])])/4 if r['method']=='mean4' else None
    folder = root/match_id/role
    folder.mkdir(parents=True)
    rows = []
    for variant in NUMERIC:
        p = settings(cfg,dict(c,variant=variant))
        w = Outer(p,c)
        tr,result = w.run_loop(r['method'],'50',fixed_axis=axis)
        digest = sha256(tr.tobytes()).hexdigest()
        if variant=='original' and digest!=r['digest']:
            raise ValueError(c['parent'])
        np.savez_compressed(folder/(variant+'.npz'),trace=tr)
        f = np.linalg.norm(tr[:,6:9],axis=1)
        k = round(5/p['dt_ms'])
        smooth = np.convolve(f,np.ones(k)/k,'valid').max()
        rows.append(dict(match=match_id,role=role,parent=c['parent'],geometry=c['geometry'],
                         noise=c['noise'],delay_ms=c['delay_ms'],mount_mm=c['mount_mm'],
                         variant=variant,dt_ms=p['dt_ms'],**result,mean5_n=smooth,
                         smooth_over12=smooth>12,flip=result['completed']!=(role=='control'),
                         digest=digest))
    return rows


def summarize(rows):
    stats = []
    for role in ('stop','control'):
        group = [r for r in rows if r['role']==role]
        base = {r['match']:float(r['peak_n']) for r in group if r['variant']=='original'}
        for variant in NUMERIC:
            g = [r for r in group if r['variant']==variant]
            if len(g)!=14 or {r['match'] for r in g}!=base.keys():
                raise ValueError('numeric coverage')
            stats.append(dict(role=role,variant=variant,n=len(g),
                completed=sum(r['reason']=='ok' for r in g),load=sum(r['reason']=='load' for r in g),
                flips=sum((r['reason']=='ok')!=(role=='control') for r in g),
                over12=sum(float(r['peak_n'])>12 for r in g),
                smooth_over12=sum(float(r['mean5_n'])>12 for r in g),
                max_peak_change=max(abs(float(r['peak_n'])-base[r['match']]) for r in g)))
    return stats


def run():
    with record_run('menu_numeric',CFG) as rec:
        (rec.path/'protocol.md').write_bytes(PROTOCOL.read_bytes())
        (rec.path/'addendum.md').write_bytes((PROTOCOL.parent/'20261223_menu_numeric_addendum.md').read_bytes())
        jobs = [(rec.parameters,rec.path,*item) for item in match(rec.parameters)]
        with ProcessPoolExecutor(3) as pool:
            rows = [r for part in pool.map(simulate,jobs) for r in part]
        save(rec.path/'numeric.csv',rows)
        save(rec.path/'numeric_summary.csv',summarize(rows))
        rec.summary.update(rows=len(rows),controls=len({r['parent'] for r in rows if r['role']=='control'}))
    print(rec.path)


if __name__=='__main__':
    run()
