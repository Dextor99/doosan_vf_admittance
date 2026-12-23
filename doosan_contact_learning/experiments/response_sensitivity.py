"""Post-hoc robustness of the 4 mm comparison, same stress grid."""
from concurrent.futures import ProcessPoolExecutor
from hashlib import sha256
import numpy as np
from .peg_response import CFG, ROOT, CASES, LOOPS, Outer, design, settings, record_run, save
from .peg_factorial import NUMERIC


def simulate(job):
    cfg,c,v,root = job
    w = Outer(settings(cfg,dict(c,variant=v)),c)
    folder = root/v/c['parent']
    folder.mkdir(parents=True)
    rows = []
    for loop in LOOPS:
        tr,r = w.run_loop('moment4',loop)
        start = np.flatnonzero(tr[:,18]==5)[0]
        np.savez_compressed(folder/(loop+'.npz'),trace=tr)
        rows.append(dict(parent=c['parent'],variant=v,loop=loop,**r,
                         prefix=sha256(tr[:start].tobytes()).hexdigest(),
                         digest=sha256(tr.tobytes()).hexdigest()))
    if len({r['prefix'] for r in rows})!=1:
        raise ValueError('prefix')
    return rows


if __name__=='__main__':
    with record_run('response_sensitivity',CFG) as rec:
        (rec.path/'protocol.md').write_bytes((ROOT/'docs/reviews/20261223_response_sensitivity.md').read_bytes())
        jobs = [(rec.parameters,c,v,rec.path) for c in design(rec.parameters,'stress')
                if c['variant'] in CASES for v in NUMERIC[1:]]
        with ProcessPoolExecutor(9) as pool:
            rows = [row for group in pool.map(simulate,jobs) for row in group]
        save(rec.path/'episodes.csv',rows)
        rec.summary.update(rows=len(rows),parents=len(jobs))
    print(rec.path)
