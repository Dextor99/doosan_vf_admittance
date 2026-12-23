"""Audit selected tables without MuJoCo. Optionally verify dense trajectories."""
from pathlib import Path
from hashlib import sha256
from statistics import mean
import csv
import argparse
import json

ROOT = Path(__file__).resolve().parents[1]
DATA = ROOT/'docs/evidence/response'
OLD = DATA.parent/'peg_factorial'


def read(path):
    with path.open() as f:
        return list(csv.DictReader(f))


def require(ok, message):
    if not ok:
        raise ValueError(message)


def summary(batch, rows):
    old = {(r['parent'],r['method']):r for r in read(OLD/(batch+'.csv'))}
    keys = {(r['parent'],r['method'],r['loop']) for r in rows}
    numeric = batch=='numeric'
    require(len(keys)==len(rows)==(256 if numeric else 640),'duplicates or missing')
    for r in rows:
        if r['loop']=='off':
            require(old[r['parent'],r['method']]['digest']==r['digest'],'original digest')
        if numeric:
            require(r['full_base']==old[r['geometry']+'_original',r['method']]['peak_n'],'base')
        else:
            require(float(r['offset_mm'])<=2.000001,'offset')
    if numeric:
        for variant in ['half','mesh','stiff','soft']:
            group = [r for r in rows if r['variant']==variant]
            require(len(group)==64,'numeric cells')
            def maximum(a,b):
                return max(abs(float(r[a])-float(r[b])) for r in group)
            worst = max(group,key=lambda r:abs(float(r['peak_n'])-float(r['full_base'])))
            yield dict(variant=variant,full=maximum('peak_n','full_base'),
                       fixed=maximum('fixed_peak','base_peak'),online=maximum('online_peak','fixed_peak'),
                       fixed5=maximum('fixed_mean5','base_mean5'),online5=maximum('online_mean5','fixed_mean5'),
                       worst=worst['geometry'],method=worst['method'])
        return
    for method in ('moment','moment4'):
        for variant in ('all','baseline','parallel','oblique','lag'):
            group = {(r['parent'],r['loop']):r for r in rows if r['method']==method
                     and variant in ('all',r['variant'])}
            loops = ('off','50','100','200','variable')
            for loop in loops:
                g = [r for (_,l),r in group.items() if l==loop]
                require(len(g)==(64 if variant=='all' else 16),'loop grid')
                require(all(r['prefix']==group[r['parent'],'off']['prefix'] for r in g),'prefix')
                def ok(r):
                    return int(r['completed']=='True')
                diff = [ok(group[r['parent'],'variable'])-ok(r) for r in g]
                yield dict(method=method,variant=variant,loop=loop,n=len(g),ok=sum(map(ok,g)),
                           load=sum(r['reason']=='load' for r in g),
                           variable_gains=diff.count(1),variable_losses=diff.count(-1),
                           **{k:mean(float(r[k]) for r in g) for k in ('peak_n','impulse_ns','time_s')})


def audit(batch,folder,rows):
    import numpy as np
    from .peg_response import metrics
    for r in rows:
        with np.load(folder/r['parent']/(r['method']+'_'+r['loop']+'.npz')) as z:
            tr = z['trace']
            require(sha256(tr.tobytes()).hexdigest()==r['digest'],'raw digest')
            dt = .5 if r['variant']=='half' else 1
            force = np.linalg.norm(tr[:,6:9],axis=1)
            require(force.max()==float(r['peak_n']) and
                    abs(force.sum()*dt*.001-float(r['impulse_ns']))<1e-9,'force')
            load = force.max()>12 or np.linalg.norm(tr[:,9:12],axis=1).max()>.5
            require(load==(r['reason']=='load'),'load')
            if batch=='numeric':
                replay = z['replay']
                require(sha256(replay.tobytes()).hexdigest()==r['replay_digest'],'replay')
                base = np.load(folder/(r['geometry']+'_original')/(r['method']+'_off.npz'))['trace']
                n = int(min(len(base),len(tr)*dt,len(replay)*dt))
                require(n==int(r['window_ms']),'window')
                ratio = round(1/dt)
                np.testing.assert_allclose(replay[ratio-1:n*ratio:ratio,3:6],base[:n,3:6],atol=1e-10,rtol=0)
                for label,x,h in [('base',base,1),('fixed',replay,dt),('online',tr,dt)]:
                    for k,v in metrics(x[:round(n/h)],h).items():
                        require(float(r[label+'_'+k])==v,k)
            else:
                start = np.flatnonzero(tr[:,18]==5)[0]
                require(sha256(tr[:start].tobytes()).hexdigest()==r['prefix'],'raw prefix')
                require((r['completed']=='True')==(not load and r['held']=='True'
                        and r['legal']=='True' and len(tr)<6000),'outcome')


def main(export=None,raw=False):
    if export:
        DATA.mkdir(exist_ok=True)
        index = dict(runs=dict(zip(('numeric','stress'),export)),files={})
    else:
        index = json.loads((DATA/'index.json').read_text())
    for batch in ('numeric','stress'):
        folder = ROOT/'outputs'/('response_'+batch)/index['runs'][batch]
        source = DATA/(batch+'.csv')
        table = DATA/(batch+'_summary.csv')
        rows = read(folder/'episodes.csv' if export else source)
        results = list(summary(batch,rows))
        if raw or export:
            audit(batch,folder,rows)
        if export:
            source.write_bytes((folder/'episodes.csv').read_bytes())
            with table.open('w') as f:
                writer = csv.DictWriter(f,fieldnames=results[0],lineterminator='\n')
                writer.writeheader()
                writer.writerows(results)
        for p in (source,table):
            digest = sha256(p.read_bytes()).hexdigest()
            if export:
                index['files'][p.name] = digest
            require(index['files'][p.name]==digest,p.name)
        require(read(table)==[{k:str(v) for k,v in r.items()} for r in results],'summary')
        print(batch,len(rows),'verified')
    if export:
        (DATA/'index.json').write_text(json.dumps(index,indent=2)+'\n')


if __name__=='__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--export',nargs=2,metavar=('NUMERIC','STRESS'))
    parser.add_argument('--raw',action='store_true')
    args = parser.parse_args()
    main(args.export,args.raw)
