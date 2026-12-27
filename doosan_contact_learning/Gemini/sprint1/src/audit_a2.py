"""Optional offline replay of the local --keep-prefixes archives, without truth channels."""
from hashlib import sha256

import numpy as np

from assembly_lab.v7_contact import CYCLE, DELAY
from .a2_control import DEADBAND_N, DeadbandXY, METHODS, Observation, decisions
from .a2_geometry import FIXTURES
from .analyze_a2 import audit, groups, read_summary
from .run_a2 import LOCAL, cohort, disturbance


def first_hit(z, measured):
    # Exclude the final 50 ms hold. Only evaluate blocks available before that hold.
    end = len(z)-1-5*CYCLE
    if end <= 0 or end % CYCLE:
        raise ValueError("incomplete probe")
    k = np.arange(CYCLE, end+1, CYCLE)[:, None] - DELAY - np.arange(CYCLE-2, -1, -2)
    mask = measured[k, 2] > .35
    triggers = np.flatnonzero(mask.sum(axis=1) >= 3)
    if not len(triggers):
        return None
    i = triggers[0]
    if (i+1)*CYCLE != end:
        raise ValueError("continued past first trigger")
    hits = k[i, mask[i]]
    return Observation(int(hits[-1]), float(np.median(z[hits])), tuple(np.median(measured[hits], axis=0)))


def verify():
    rows = read_summary()
    audit(rows)
    probes = groups(rows, "case", "contact_ms")
    lookup = {f.key: (i, f) for i, f in enumerate(FIXTURES)}
    replayed = blocked = exceedances = 0
    drift = []
    for (case, tau), block in probes.items():
        r = block[0]
        i, f = lookup[r["key"]]
        parent = int(r["parent"])
        noise = disturbance(i, parent)
        with np.load(LOCAL/f"{case}-{int(tau)}ms.npz", allow_pickle=False) as data:
            raw, error, camera = data["raw"], data["error"], data["camera"]
        if len(raw)-1 != r["fork"] or sha256(raw.tobytes()).hexdigest() != r["prefix_sha256"]:
            raise ValueError(f"prefix mismatch {case}")
        np.testing.assert_array_equal(error, noise[:len(raw)])
        np.testing.assert_array_equal(camera, cohort(i)[1][parent])
        if r["common"]:
            blocked += 1
            continue
        # Keep only encoder height and the six noisy wrench components.
        signal = first_hit(raw[:, 3], raw[:, 8:14]+error)
        actions, mode = decisions(f, signal, camera)
        if (mode != r["inferred_mode"] or r["sample"] != (signal.sample if signal else None)
                or r["probe_z_mm"] != (signal.height if signal else None)
                or r["probe_fz_N"] != (signal.wrench[2] if signal else None)):
            raise ValueError(f"signal mismatch {case}")
        for row in block:
            if row["method"] != METHODS[3]:
                np.testing.assert_array_equal(actions[METHODS.index(row["method"])],
                                              [row[k] for k in ("dx_mm", "dy_mm", "turn_deg")])
                replayed += 1
        if tau == 3:
            # Counterfactual free space for the regular 1.35 s descent, no contact forces.
            servo = DeadbandXY()
            start = len(raw)-1 + 71*CYCLE-DELAY
            samples = noise[start:start+135*CYCLE:CYCLE, :2]
            exceedances += np.count_nonzero(np.linalg.norm(samples, axis=1) > DEADBAND_N)
            for sample in samples:
                servo.update(sample)
            drift.append(float(np.linalg.norm(servo.offset)*1000))
    print(f"Verified {len(probes)} prefix digests, camera values and noise streams, "
          f"{blocked} common stops. Reproduced {replayed} online actions.")
    print(f"Noise-only 135 ticks, 3 ms cohort, n={len(drift)}, exact zero={drift.count(0.)}, "
          f"over {DEADBAND_N} N={exceedances}/{135*len(drift)}, p50/p95/max mm={np.percentile(drift, [50, 95, 100]).tolist()}")


if __name__ == "__main__":
    verify()
