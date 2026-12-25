"""Offline MuJoCo recovery checks with synthetic camera outages."""
import csv
import hashlib
import json
from pathlib import Path

import mujoco as mj
import numpy as np

from contact_sim.observation_queue import Frame, project
from experiments.cross_v54 import build, yaw_step
from experiments.v70_d04_review import SCALE
from experiments.v70_d05_demo import fit_frozen
from experiments.yaw_sequence import score
from policy.v70_b4r import choose_observed
from policy.v70_recovery import VisionRecovery, seating_transition

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / 'docs/V70/work/d05_recovery'
CASES = {
    'nominal': (None, None),
    'short_outage': ((300, 480), None),
    'long_outage': ((300, 900), None),
    'seating_vision_outage': ((2450, 2580), None),
    'seating_wrench_outage': (None, (2450, 2800)),
}


def run_case(name, dropout, wrench_dropout, frozen, cfg):
    case = dict(task='I', error_x=0., error_y=0., yaw=0., mu=.18, chamfer_mm=0.)
    spec, ctl = dict(cfg['I'], yaw_joint=True), cfg['controller']
    model = build(spec, case, .001)[0]
    data = mj.MjData(model)
    data.qpos[2] = .006
    frames, decisions, trace = [], [], []
    cmd = np.array([0., 0., 6., 0.])
    ages = dict(vision=100, wrench=20, tracking=20)
    recovery = VisionRecovery(wait_ms=250, max_recoveries=1)
    deadline, end, stop, last_w = 6000, None, '', np.zeros(6)
    release_start = None
    for now in range(deadline):
        obscured = dropout is not None and dropout[0] <= now < dropout[1]
        if now % 50 == 0 and not obscured:
            frames.append(Frame('vision', now//50, now, now+20, (0., 0., 0.), stage='C'))
        if now % 5 == 0:
            wrench_obscured = wrench_dropout is not None and wrench_dropout[0] <= now < wrench_dropout[1]
            if not wrench_obscured:
                frames.append(Frame('wrench', now//5, now, now+1,
                                    tuple(float(x) for x in last_w / SCALE), stage='C'))
            q = data.qpos.copy()
            frames.append(Frame('tracking', now//5, now, now+1,
                                tuple(float(x) for x in [*(q[:3]*1000), q[3]/.1]), stage='C'))
        if release_start is not None and now == release_start+150:
            break
        if release_start is None and now >= 30 and now % 10 == 0:
            view = project(frames, stage='C', now_ms=now, deadline_ms=deadline, max_age_ms=ages)
            tracking = [r for r in view.readings if r.source == 'tracking']
            z_bound = .04 if not tracking or tracking[-1].values[2] < -8 else .4
            observed = choose_observed(frames, now_ms=now, deadline_ms=deadline, max_age_ms=ages,
                            model=frozen, target_z=-11., force_target=np.zeros(6),
                            lower=[-.4,-.4,-z_bound,-.04], upper=[.4,.4,z_bound,.04],
                            vision_weight=1., axial_settings=dict(increment=.04, limit=.6, reaction_sign=1))
            action = observed.action
            state = recovery.step(now_ms=now, deadline_ms=deadline, status=action.status,
                                  vision_sample_ms=action.vision_sample_ms)
            decisions.append(dict(time_ms=now, status=action.status, state=state.state, reason=state.reason,
                                  vision_sample_ms=action.vision_sample_ms, wrench_sample_ms=action.wrench_sample_ms,
                                  tracking_sample_ms=observed.pose_sample_ms,
                                  observed_z_mm=None if observed.pose is None else observed.pose[2],
                                  axial_target=action.axial_target, increment=action.increment))
            if state.state == 'exit':
                stop = state.reason
                break
            end, ready, seating_error = seating_transition(
                now_ms=now, deadline_ms=deadline, state=state.state,
                observed_depth_mm=None if observed.pose is None else observed.pose[2],
                seating_since_ms=end)
            decisions[-1]['seating_since_ms'] = end
            decisions[-1]['release_ready'] = ready
            if seating_error:
                stop = seating_error
                break
            if ready:
                release_start = now
            if state.state == 'hold':
                pose = np.asarray(observed.pose)
                cmd = np.r_[pose[:3], pose[3]*.1]
            elif end is None:
                pose = np.asarray(observed.pose)
                delta = np.asarray(action.increment)
                cmd = np.r_[pose[:3]+delta[:3], (pose[3]+delta[3])*.1]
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
    outcome = score(tr, case, end or 0, stop)
    outcome.update(case=name, dropout_ms=dropout, wrench_dropout_ms=wrench_dropout, recoveries=recovery.retries,
                   release_start_ms=release_start, decisions=len(decisions),
                   hold_decisions=sum(d['state']=='hold' for d in decisions),
                   scope='simulated ideal inputs; development examples, not hardware')
    np.savez_compressed(OUT/f'{name}_trace.npz', trace=tr)
    with (OUT/f'{name}_decisions.csv').open('w', encoding='utf8', newline='') as stream:
        fields = ['time_ms','status','state','reason','vision_sample_ms','wrench_sample_ms',
                  'tracking_sample_ms','observed_z_mm','axial_target','increment',
                  'seating_since_ms','release_ready']
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        writer.writerows(decisions)
    return outcome


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    cfg = json.loads((ROOT/'configs/peg_factorial.json').read_text())
    frozen = fit_frozen()
    results = [run_case(name, *outages, frozen, cfg) for name, outages in CASES.items()]
    paths = ['experiments/v70_d05_recovery.py', 'policy/v70_b4r.py', 'policy/v70_recovery.py',
             'experiments/v70_d05_demo.py', 'experiments/v70_d04_review.py',
             'experiments/cross_v54.py', 'experiments/yaw_sequence.py',
             'contact_sim/paired_v54.py', 'contact_sim/placement.py',
             'contact_sim/observation_queue.py', 'configs/peg_factorial.json']
    evidence = {'results': results, 'model_sha256': hashlib.sha256(frozen.tobytes()).hexdigest(),
                'source_sha256': {p:hashlib.sha256((ROOT/p).read_bytes()).hexdigest() for p in paths}}
    (OUT/'summary.json').write_text(json.dumps(evidence, indent=2, ensure_ascii=False)+'\n', encoding='utf8')
    print(json.dumps(results, indent=2, ensure_ascii=False))


if __name__ == '__main__':
    main()
