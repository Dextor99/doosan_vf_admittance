"""Recompute per-setting paired statistics. Keep all starts including failures."""
import argparse
import csv
from statistics import mean
from math import fsum
import json
import random
from hashlib import sha256
from .response_review import ROOT,DATA,read,require

TABLE = DATA/'sensitivity.csv'
SUMMARY = DATA/'robustness.csv'
INDEX = DATA/'sensitivity.json'


def paired(rows,base):
    parents = {r['parent']:int(r['block']) for r in base}
    require(len(parents)==64 and len(rows)==1280,'grid size')
    for variant in ('original','half','mesh','stiff','soft'):
        group = base if variant=='original' else [r for r in rows if r['variant']==variant]
        lookup = {(r['parent'],r['loop']):r for r in group}
        require(len(lookup)==len(group)==320,'matched grid')
        oracle = mean(min(float(r['impulse_ns']) for r in group if r['parent']==p
                          and r['completed']=='True') for p in parents)
        for loop in ('off','50','100','200','variable'):
            g = [lookup[p,loop] for p in parents]
            for r in g:
                require(r['prefix']==lookup[r['parent'],'off']['prefix'],'matched commands')
            diff = [float(r['impulse_ns'])-float(lookup[r['parent'],'50']['impulse_ns']) for r in g]
            blocks = [mean(d for d,b in zip(diff,parents.values()) if b==i) for i in range(8)]
            rng = random.Random(540613)
            draws = sorted(fsum(rng.choices(blocks,k=8))/8 for _ in range(4000))
            yield dict(variant=variant,loop=loop,n=len(g),ok=sum(r['completed']=='True' for r in g),
                       load=sum(r['reason']=='load' for r in g),
                       **{k:mean(float(r[k]) for r in g) for k in ('peak_n','impulse_ns','time_s')},
                       oracle=oracle,minus50=mean(diff),lo=draws[99],hi=draws[3899],below50=sum(x<0 for x in diff),
                       above50=sum(x>0 for x in diff))


def audit(root,rows):
    import numpy as np
    for r in rows:
        with np.load(root/r['variant']/r['parent']/(r['loop']+'.npz')) as z:
            tr = z['trace']
        require(sha256(tr.tobytes()).hexdigest()==r['digest'],'trace')
        dt = .0005 if r['variant']=='half' else .001
        start = np.flatnonzero(tr[:,18]==5)[0]
        require(sha256(tr[:start].tobytes()).hexdigest()==r['prefix'],'prefix')
        f = np.linalg.norm(tr[:,6:9],axis=1)
        require(f.max()==float(r['peak_n']) and abs(f.sum()*dt-float(r['impulse_ns']))<1e-9,'load metrics')
        load = f.max()>12 or np.linalg.norm(tr[:,9:12],axis=1).max()>.5
        require(load==(r['reason']=='load'),'cutoff')
        held = np.all(-tr[-round(.15/dt):,2]>=15)
        require((r['completed']=='True')==(held and not load and r['legal']=='True'
                and r['held']=='True' and len(tr)*dt<6),'completion')


def main(export=None,raw=False):
    info = dict(run=export) if export else json.loads(INDEX.read_text())
    root = ROOT/'outputs/response_sensitivity'/info['run']
    base = [r for r in read(DATA/'stress.csv') if r['method']=='moment4']
    rows = read(root/'episodes.csv' if export else TABLE)
    result = list(paired(rows,base))
    if raw or export:
        audit(root,rows)
    if export:
        TABLE.write_bytes((root/'episodes.csv').read_bytes())
        with SUMMARY.open('w') as f:
            w = csv.DictWriter(f,fieldnames=result[0],lineterminator='\n')
            w.writeheader()
            w.writerows(result)
        info['sha256'] = sha256(TABLE.read_bytes()).hexdigest()
        INDEX.write_text(json.dumps(info,indent=2)+'\n')
    require(sha256(TABLE.read_bytes()).hexdigest()==info['sha256'],'table')
    require(read(SUMMARY)==[{k:str(v) for k,v in r.items()} for r in result],'summary')
    print('1280 sensitivity runs and 25 paired summaries verified')


if __name__=='__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--export')
    parser.add_argument('--raw',action='store_true')
    args = parser.parse_args()
    main(args.export,args.raw)
