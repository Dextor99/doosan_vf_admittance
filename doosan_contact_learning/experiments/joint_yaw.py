"""Yaw and translation forks under independently crossed visual availability."""
from concurrent.futures import ProcessPoolExecutor

from .cross_v54 import CFG, ROOT, record_run, save, decision, VIEWS, yaw_trial

PROTOCOL = ROOT/'docs/reviews/20261223_joint_protocol.md'


def simulate(job):
    return yaw_trial(job,joint=True)


def run():
    with record_run('joint_yaw',CFG) as rec:
        (rec.path/'protocol.md').write_bytes(PROTOCOL.read_bytes())
        jobs = []
        for seed in (rec.parameters['seed'],540620):
            folder = rec.path/str(seed)
            folder.mkdir()
            jobs.extend((dict(rec.parameters,seed=seed),b,a,mu,folder)
                        for b in range(8) for a in (-6,0,6) for mu in rec.parameters['friction'])
        with ProcessPoolExecutor(8) as pool:
            rows = [r for part in pool.map(simulate,jobs) for r in part]
        save(rec.path/'episodes.csv',rows)
        rec.summary.update(parents=len(jobs),branches=len(rows))
    print(rec.path)


if __name__=='__main__':
    run()
