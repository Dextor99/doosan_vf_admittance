"""Fixed-amplitude counterfactuals on matched V5.4 development parents."""
from concurrent.futures import ProcessPoolExecutor
from hashlib import sha256
from math import cos, sin, pi
import numpy as np
from .peg_response import CFG, ROOT, Outer, design, settings, record_run, save

PROTOCOL = ROOT/'docs/reviews/20261223_first_step_protocol.md'
ACTIONS = {0: 'vision', 2: 'forced2', 4: 'forced4'}
CHANNELS = ('fx','fy','fz','mx','my','mz')


def parents(cfg):
    for c in design(cfg,'main'):
        a = c['block']*pi/4
        for shift in (0,1,-1):
            x,y = shift*cos(a),shift*sin(a)
            yield dict(c, parent=f"{c['parent']}_{shift}", shift_mm=shift,
                       mount_x=x, mount_y=y, error_x=c['error_x']+x, error_y=c['error_y']+y)


def simulate(job):
    cfg,c,root = job
    folder = root/c['parent']
    folder.mkdir()
    w = Outer(settings(cfg,c),c)
    rows = []
    for mm,method in ACTIONS.items():
        tr,r = w.run_loop(method,'50')
        if not np.isclose(np.hypot(r['move_x'],r['move_y']),mm) or r['arrival_ms'] >= r['decision_ms']:
            raise ValueError(c['parent'])
        v = tr[w.k-1,12:18]-w.baseline
        rows.append(dict(**c, **r, mm=mm, **dict(zip(CHANNELS,v)),
                         prefix=sha256(tr[:w.k].tobytes()).hexdigest(),
                         digest=sha256(tr.tobytes()).hexdigest()))
        np.savez_compressed(folder/f'{mm}.npz',trace=tr)
    if len({r['prefix'] for r in rows}) != 1:
        raise ValueError('different prefixes')
    return rows


def run():
    with record_run('peg_first_step',CFG) as rec:
        (rec.path/'protocol.md').write_bytes(PROTOCOL.read_bytes())
        jobs = [(rec.parameters,c,rec.path) for c in parents(rec.parameters)]
        with ProcessPoolExecutor(9) as pool:
            rows = [r for group in pool.map(simulate,jobs) for r in group]
        save(rec.path/'episodes.csv',rows)
        rec.summary.update(parents=len(jobs),rows=len(rows))
    print(rec.path)


if __name__ == '__main__':
    run()
