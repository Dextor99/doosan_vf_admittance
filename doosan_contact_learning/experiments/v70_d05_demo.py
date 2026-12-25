"""Development-only MuJoCo B4-R-style periodic replay with independent scorer."""
import csv
import hashlib
import json
from pathlib import Path

import mujoco as mj
import numpy as np

from contact_sim.observation_queue import Frame, project
from experiments.cross_v54 import build, yaw_step
from experiments.v70_d04_review import SCALE, files, samples
from experiments.yaw_sequence import score
from policy.v70_b4r import choose_observed
from policy.v70_recovery import seating_transition

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / 'docs/V70/work/d05'


def fit_frozen():
    features, targets = [], []
    for block, path in files():
        if block >= 4:
            continue
        with np.load(path, allow_pickle=False) as archive:
            for _, f, y, _ in samples(archive['trace']):
                features.append(f)
                targets.append(y)
    f, y = np.asarray(features).T, np.asarray(targets).T
    prior = np.zeros((6, 19))
    prior[:, 6:12] = np.eye(6)
    return np.linalg.solve(np.eye(19) + f @ f.T, (y @ f.T + prior).T).T


def run():
    cfg = json.loads((ROOT/'configs/peg_factorial.json').read_text())
    case = dict(task='I', error_x=0., error_y=0., yaw=0., mu=.18, chamfer_mm=0.)
    spec = dict(cfg['I'], yaw_joint=True)
    model = build(spec, case, .001)[0]
    data = mj.MjData(model)
    data.qpos[2] = .006
    ctl = cfg['controller']
    frozen = fit_frozen()
    frames = []
    rows = []
    trace = []
    cmd = np.array([0., 0., 6., 0.])
    ages = dict(vision=100, wrench=20, tracking=20)
    deadline = 6000
    end, stop = None, ''
    last_w = np.zeros(6)
    release_start = None
    for now in range(deadline):
        if now % 50 == 0:
            # Simulated camera target is exact here; delivery still arrives later.
            frames.append(Frame('vision', now//50, now, now+20, (0., 0., 0.), stage='C'))
        if now % 5 == 0:
            frames.append(Frame('wrench', now//5, now, now+1,
                                tuple(float(x) for x in last_w / SCALE), stage='C'))
            q = data.qpos.copy()
            frames.append(Frame('tracking', now//5, now, now+1,
                                tuple(float(x) for x in [*(q[:3]*1000), q[3]/.1]), stage='C'))
        if release_start is not None and now == release_start + 150:
            break
        if release_start is None and now % 10 == 0:
            # Development revision after recording the early-release impact:
            # reduce the command offset near the seat and approach it before release.
            view = project(frames, stage='C', now_ms=now, deadline_ms=deadline, max_age_ms=ages)
            tracking = [r for r in view.readings if r.source == 'tracking']
            z_bound = .04 if not tracking or tracking[-1].values[2] < -8 else .4
            observed = choose_observed(frames, now_ms=now, deadline_ms=deadline, max_age_ms=ages,
                            model=frozen, target_z=-11., force_target=np.zeros(6),
                            lower=[-.4,-.4,-z_bound,-.04], upper=[.4,.4,z_bound,.04],
                            vision_weight=1.)
            action = observed.action
            rows.append(dict(time_ms=now, status=action.status, vision_sample_ms=action.vision_sample_ms,
                             wrench_sample_ms=action.wrench_sample_ms, tracking_sample_ms=observed.pose_sample_ms,
                             observed_z_mm=None if observed.pose is None else observed.pose[2], objective=action.objective,
                             saturated=action.saturated, increment=action.increment))
            if action.status == 'ok':
                pose = np.asarray(observed.pose)
                end, ready, seating_error = seating_transition(
                    now_ms=now, deadline_ms=deadline, state='run', observed_depth_mm=pose[2],
                    seating_since_ms=end)
                if seating_error:
                    stop = seating_error
                    break
                if ready:
                    release_start = now
                if end is None:
                    delta = np.asarray(action.increment)
                    cmd = np.r_[pose[:3] + delta[:3], (pose[3] + delta[3])*.1]
            elif now >= 30:
                stop = action.status
                break
        free = release_start is not None
        q, w, pen = yaw_step(model, data, ctl, spec, cmd, free)
        trace.append([*q, *cmd, *w, pen, float(free), *data.qfrc_applied[:3]])
        last_w = w
        if np.linalg.norm(w[:3]) > ctl['max_n'] or np.linalg.norm(w[3:]) > ctl['max_nm']:
            stop = 'load'
            break
    tr = np.asarray(trace)
    if not stop and len(tr) >= deadline:
        stop = 'timeout'
    # Existing scorer is separate from controller and only runs after the trajectory.
    result = score(tr, case, end or 0, stop)
    tracked = ['experiments/v70_d05_demo.py', 'policy/v70_b4r.py', 'policy/v70_recovery.py',
               'experiments/v70_d04_review.py', 'experiments/yaw_sequence.py',
               'contact_sim/observation_queue.py', 'configs/peg_factorial.json']
    result.update(method='B4-R-frozen-development', controls=len(rows),
                  release_start_ms=release_start, scope='MuJoCo ideal simulation only',
                  observation_delay_ms=dict(vision=20,wrench=1), deadline_ms=deadline,
                  frozen_model_sha256=hashlib.sha256(frozen.tobytes()).hexdigest(),
                  source_sha256={p:hashlib.sha256((ROOT/p).read_bytes()).hexdigest()
                                 for p in tracked})
    OUT.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(OUT/'trajectory.npz', trace=tr)
    with (OUT/'decisions.csv').open('w', encoding='utf8', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=['time_ms','status','vision_sample_ms','wrench_sample_ms',
                                                    'tracking_sample_ms','observed_z_mm',
                                                    'objective','saturated','increment'])
        writer.writeheader()
        writer.writerows(rows)
    (OUT/'score.json').write_text(json.dumps(result, indent=2, ensure_ascii=False)+'\n', encoding='utf8')
    print(json.dumps(result, indent=2, ensure_ascii=False))


if __name__ == '__main__':
    run()
