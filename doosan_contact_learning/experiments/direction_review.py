"""Audit matched trajectories and compare direction estimators within trigger."""
import argparse
from collections import defaultdict
import csv
from hashlib import sha256
import json
from statistics import mean

import numpy as np

from contact_sim.paired_v54 import forced_axis
from .peg_direction import (CFG, CHANNELS, METRICS, MODES, OLD, PROTOCOL, ROOT,
                            TRIGGERS, grid, methods, previous, save, window)

OUT = ROOT/'docs/evidence/direction'
FACTORS = ('seed_group','mount_mm','delay_ms','noise','camera_mm')
OBS = tuple(f'{k}_{i}' for i in range(4) for k in CHANNELS)


def peg_reason(tr,r,load):
    """Independent 1 ms, zero yaw, 32-sided V5.4 peg score in mm."""
    if load:
        return 'load'
    if len(tr)==6000:
        return 'timeout'
    # Half-space normals lie halfway between successive vertices.
    a = (np.arange(32)+.5)*np.pi/16
    normals = np.column_stack((np.cos(a),np.sin(a)))
    clearance = 12-10*np.cos(np.pi/32)
    depth = -tr[:,2]
    xy = tr[:,:2]+[float(r['error_x']),float(r['error_y'])]
    inside = (xy@normals.T).max(axis=1)<=clearance+1
    bevel = float(r['chamfer_mm'])
    if np.any((depth>bevel+1)&~inside):
        return 'geometry'
    reached = inside & (depth>=15) & (depth-bevel>=12)
    return 'ok' if len(tr)>=150 and reached[-150:].all() else 'unseated'


def verify_trace(tr,r,frames):
    delay = int(r['delay_ms'])
    if (sha256(tr.tobytes()).hexdigest()!=r['digest'] or
            sha256(tr[:620].tobytes()).hexdigest()!=r['prefix']):
        raise ValueError('trajectory mismatch')
    np.testing.assert_array_equal(window(tr,delay),frames)
    arrivals = np.arange(600,620,5)
    np.testing.assert_array_equal(tr[arrivals,19:21],np.column_stack((arrivals-delay,arrivals)))
    if 'sample_force_n' in r:
        np.testing.assert_allclose(float(r['sample_force_n']),np.linalg.norm(tr[615-delay,6:9]),rtol=1e-12)
    force = np.linalg.norm(tr[:,6:9],axis=1)
    load = (force>12)|(np.linalg.norm(tr[:,9:12],axis=1)>.5)
    if load[:-1].any() or peg_reason(tr,r,load[-1])!=r['reason']:
        raise ValueError('endpoint mismatch')
    np.testing.assert_allclose([force.sum()*.001,len(tr)*.001],
                               [r['impulse_ns'],r['time_s']],rtol=1e-12)
    if r['method']!='vision':
        end = tr[tr[:,18]==4][-1,3:5]
        np.testing.assert_allclose(end,[r['move_x'],r['move_y']],atol=1e-12)


def audit(group,c,old,raw):
    return audit_menu(group,c,old,raw,methods,weak_archive=True)


def audit_menu(group,c,old,raw,select,*,weak_archive=False):
    first = next(iter(group.values()))
    frames = np.array([float(first[k]) for k in OBS]).reshape(4,6)
    if not np.isfinite(frames).all():
        raise ValueError('invalid observations')
    menu = select(frames)
    if group.keys()!=set(menu.values()):
        raise ValueError('branch coverage')
    if weak_archive and c['batch']=='original':
        if old.keys()!={menu[t+'_single'] for t in TRIGGERS}:
            raise ValueError('original action mismatch')
    for method in old.keys() & group.keys():
        if any(group[method][k]!=old[method][k] for k in (*METRICS,'digest','prefix')):
            raise ValueError('original outcome mismatch')
    for method,r in group.items():
        if (any(r[k]!=first[k] for k in (*OBS,'prefix')) or
                any(r[k]!=str(v) for k,v in c.items()) or
                float(r['arrival_ms'])!=615 or float(r['decision_ms'])!=620 or
                float(r['last_sample_ms'])!=615-c['delay_ms'] or
                r['completed']!=str(r['reason']=='ok')):
            raise ValueError('parent or timing mismatch')
        for k in ('move_x','move_y','impulse_ns','time_s'):
            r[k] = float(r[k])
            if not np.isfinite(r[k]):
                raise ValueError(k)
        v = frames.mean(axis=0) if method.startswith('mean') else frames[-1]
        mm = 0 if method=='vision' else int(method[-1])
        np.testing.assert_allclose([r['move_x'],r['move_y']],mm*forced_axis(v),atol=1e-12)
    if raw:
        with np.load(raw/(c['parent']+'.npz')) as data:
            if set(data.files)!=group.keys():
                raise ValueError('archive coverage')
            for method,r in group.items():
                verify_trace(data[method],r,frames)
    return {k:group[m] for k,m in menu.items()}


def direction_diagnostics(frames):
    """Post-hoc source and angle, independent of outcome and hidden geometry."""
    last,avg = frames[-1],frames.mean(axis=0)
    def source(v):
        if np.linalg.norm(v[3:5])>=.006:
            return 'moment'
        return 'force' if v[:2].any() else 'fallback'
    cosine = forced_axis(last)@forced_axis(avg)
    return source(last)+'_to_'+source(avg),np.degrees(np.arccos(np.clip(cosine,-1.,1.)))


def compare(c,actions):
    frames = np.array([float(actions['gate4_single'][k]) for k in OBS]).reshape(4,6)
    source,angle = direction_diagnostics(frames)
    gate = actions['gate4_single']['reason']=='ok'
    weak = actions['weak2_single']['reason']=='ok'
    subset = ('both_failed' if not gate and not weak else 'weak_loss' if gate and not weak
              else 'weak_win' if weak and not gate else 'both_ok')
    error = np.array([c['error_x'],c['error_y']])
    for trigger in TRIGGERS:
        base = actions[trigger+'_single']
        single = base['reason']=='ok'
        for mode in MODES:
            r = actions[trigger+'_'+mode]
            ok = r['reason']=='ok'
            move = np.array([r['move_x'],r['move_y']])
            both = ok and single
            yield dict(parent=c['parent'],batch=c['batch'],**{k:c[k] for k in FACTORS},
                       trigger=trigger,mode=mode,subset=subset,method=r['method'],
                       source=source,angle_deg=angle,
                       reason=r['reason'],completed=ok,stop=r['reason'] in ('load','timeout'),
                       changed=np.linalg.norm(move-[base['move_x'],base['move_y']])>1e-10,
                       worse=np.linalg.norm(error+move)>np.linalg.norm(error)+1e-10,
                       win=ok and not single,loss=single and not ok,both=both,
                       gate_win=ok and not gate,gate_loss=gate and not ok,
                       delta_ns=r['impulse_ns']-base['impulse_ns'] if both else '',
                       delta_s=r['time_s']-base['time_s'] if both else '')


def read(path,raw=None):
    groups = defaultdict(dict)
    with path.open() as f:
        for r in csv.DictReader(f):
            group = groups[r['parent']]
            if r['method'] in group:
                raise ValueError('duplicate branch')
            group[r['method']] = r
    expected = {c['parent']:c for c in grid(json.loads(CFG.read_bytes()))}
    _,old = previous()
    if groups.keys()!=expected.keys() or old.keys()!={n for n,c in expected.items() if c['batch']=='original'}:
        raise ValueError('grid mismatch')
    pairs = []
    for name,c in expected.items():
        actions = audit(groups[name],c,old.get(name,{}),raw)
        pairs.extend(compare(c,actions))
    return pairs


def summarize(pairs):
    bins = defaultdict(list)
    for r in pairs:
        for factor in ('all',*FACTORS,'subset','source'):
            level = 'all' if factor=='all' else r[factor]
            bins[r['batch'],r['trigger'],r['mode'],factor,level].append(r)
    rows = []
    for key,group in bins.items():
        row = dict(zip(('batch','trigger','mode','factor','level'),key),n=len(group))
        for k in ('completed','stop','changed','worse','win','loss','gate_win','gate_loss','both'):
            row[k] = sum(r[k] for r in group)
        for k in ('delta_ns','delta_s'):
            row[k] = mean(r[k] for r in group if r['both']) if row['both'] else ''
        rows.append(row)
    return rows


def review(export=None,raw=False):
    review_tables(export,raw,stage='peg_direction',out=OUT,protocol=PROTOCOL,
                  prior=OLD,read=read,summarize=summarize)


def review_tables(export,raw,*,stage,out,protocol,prior,read,summarize):
    if export:
        root = ROOT/'outputs'/stage/export
        m = json.loads((root/'manifest.json').read_bytes())
        if m['status']!='completed' or m['run_id']!=export:
            raise ValueError('run mismatch')
        for file,src in [('protocol.md',protocol),('config.json',CFG),('previous.json',prior/'index.json')]:
            if (root/file).read_bytes()!=src.read_bytes():
                raise ValueError(file)
        index = dict(run=export,sha256=m['artifact_sha256']['episodes.csv'])
        path = root/'episodes.csv'
    else:
        index = json.loads((out/'index.json').read_bytes())
        root = ROOT/'outputs'/stage/index['run']
        path = out/'episodes.csv'
    if sha256(path.read_bytes()).hexdigest()!=index['sha256']:
        raise ValueError('episode checksum')
    pairs = read(path,root if raw or export else None)
    rows = summarize(pairs)
    if export:
        out.mkdir(exist_ok=True)
        (out/'episodes.csv').write_bytes(path.read_bytes())
        (out/'index.json').write_text(json.dumps(index,indent=2)+'\n')
    for file,table in [('pairs.csv',pairs),('summary.csv',rows)]:
        if export:
            save(out/file,table)
        with (out/file).open() as f:
            if list(csv.DictReader(f))!=[{k:str(v) for k,v in r.items()} for r in table]:
                raise ValueError(file)
    print(len(pairs),'policy rows',len(rows),'summary rows verified')


if __name__=='__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--export')
    parser.add_argument('--raw',action='store_true')
    review(**vars(parser.parse_args()))
