"""Same-parent re-view and post-view grasp reference drift in the simulated D slot."""
from concurrent.futures import ProcessPoolExecutor
import numpy as np
from .cross_v54 import CFG,ROOT,record_run,save,decision,yaw_trial

PROTOCOL = ROOT/'docs/reviews/20261223_recovery_protocol.md'
POLICIES = ('hidden','yaw','xy','fallback')


def select(axis,view,position):
    turn = decision(view,'visible')
    norm = np.linalg.norm(position)
    camera = -position/norm if norm else axis
    return dict(hidden=(axis,0),yaw=(axis,turn),xy=(camera,turn),
                fallback=(camera if camera@axis<=.5 else axis,turn))


def menu(cfg,c,axis,views,tr,center):
    rng = np.random.default_rng([cfg['seed'],c['block'],189])
    obs = tr[1120,:2]*1000-center+rng.normal(0,1,2)
    choices = select(axis,views,obs)
    for shift in (0,1,-1):
        for policy,(unit,turn) in choices.items():
            yield 2,turn,2*unit,shift,dict(policy=policy,obs_x=obs[0],obs_y=obs[1],
                                           axis_x=axis[0],axis_y=axis[1])


def simulate(job):
    return yaw_trial(job,recovery=menu)


def run():
    with record_run('yaw_recovery',CFG) as rec:
        (rec.path/'protocol.md').write_bytes(PROTOCOL.read_bytes())
        jobs = []
        for seed in (rec.parameters['seed'],540620):
            folder = rec.path/str(seed)
            folder.mkdir()
            jobs.extend((dict(rec.parameters,seed=seed),b,a,mu,folder)
                        for b in range(8) for a in (-6,0,6) for mu in rec.parameters['friction'])
        with ProcessPoolExecutor(7) as pool:
            rows = [r for part in pool.map(simulate,jobs) for r in part]
        save(rec.path/'episodes.csv',rows)
        rec.summary.update(parents=len(jobs),branches=len(rows))
    print(rec.path)


if __name__=='__main__':
    run()
