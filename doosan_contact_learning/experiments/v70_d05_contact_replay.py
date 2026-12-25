"""Causal offline replay of nonzero simulated wrench; no commands are executed."""
import csv
import hashlib
import json
from pathlib import Path

import numpy as np

from contact_sim.observation_queue import Frame
from experiments.v70_d04_review import SOURCE, samples
from experiments.v70_d05_demo import fit_frozen
from policy.v70_b4r import choose_observed

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / 'docs/V70/work/d05_contact_replay'
TRACE = SOURCE / 'I_7_6_0.3_0.npz'  # block 7 is outside D04 fitting blocks 0-3


def main():
    frozen = fit_frozen()
    with np.load(TRACE, allow_pickle=False) as archive:
        trace = archive['trace']
    rows = []
    for k, feature, _, phase in samples(trace):
        pose = tuple(float(x) for x in feature[[0, 1, 2, 5]])
        wrench = tuple(float(x) for x in feature[6:12])
        # These are idealized replay inputs, not historical camera/encoder logs.
        frames = [Frame('tracking', k, k, k, pose, stage='C'),
                  Frame('wrench', k, k, k, wrench, stage='C'),
                  Frame('vision', k, k, k, (0., 0., 0.), stage='C')]
        result = choose_observed(frames, now_ms=k, deadline_ms=len(trace)+100,
                                 max_age_ms={'vision':20,'wrench':20,'tracking':20},
                                 model=frozen, target_z=-11., force_target=np.zeros(6),
                                 lower=[-.4,-.4,-.4,-.04], upper=[.4,.4,.4,.04],
                                 vision_weight=1., axial_settings={'increment':.04,'limit':.6,'reaction_sign':1})
        if result.action.status != 'ok':
            raise ValueError(f'bad replay status at {k}: {result.action.status}')
        expected = min(wrench[2]+.04, .6)
        if not np.isclose(result.action.axial_target, expected, rtol=0, atol=1e-12):
            raise ValueError('axial target mismatch')
        rows.append(dict(step=k, prior_fz_scaled=wrench[2], axial_target_scaled=result.action.axial_target,
                         contact_phase_for_scoring=phase, new_action_executed=False))
    nonzero = [r for r in rows if abs(r['prior_fz_scaled']) > 1e-5]
    if not nonzero or max(abs(r['axial_target_scaled']-.04) for r in nonzero) <= 1e-5:
        raise ValueError('no variation in axial target')
    OUT.mkdir(parents=True, exist_ok=True)
    with (OUT/'decisions.csv').open('w', newline='', encoding='utf8') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    summary = dict(scope='historical MuJoCo open-loop replay, no action executed',
                   source=str(TRACE.relative_to(ROOT)), source_sha256=hashlib.sha256(TRACE.read_bytes()).hexdigest(),
                   model_sha256=hashlib.sha256(frozen.tobytes()).hexdigest(),
                   samples=len(rows), nonzero_force_samples=len(nonzero),
                   scaled_target_min=min(r['axial_target_scaled'] for r in rows),
                   scaled_target_max=max(r['axial_target_scaled'] for r in rows),
                   note='camera and tracking are ideal replay inputs, not historical sensor frames')
    (OUT/'summary.json').write_text(json.dumps(summary, indent=2, ensure_ascii=False)+'\n', encoding='utf8')
    print(json.dumps(summary, indent=2, ensure_ascii=False))


if __name__ == '__main__':
    main()
