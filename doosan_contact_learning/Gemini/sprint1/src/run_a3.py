"""Offline S1-A3 audit of archived D12 and A2 windows."""
import argparse
import csv
from itertools import chain
from pathlib import Path

import numpy as np

from assembly_lab.protocols import STORE
from .a3_archives import OUT, a2_windows, d12_windows
from .a3_score import score
from .run_a2 import LOCAL


def write_table(name, rows):
    keys = dict.fromkeys(k for row in rows for k in row)
    with (OUT/name).open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(keys), lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)


def collect(studies, prefixes):
    audit = []
    for win in chain(d12_windows(studies), a2_windows(prefixes)):
        row = score(win)
        row["frames_checked"] = len(win.frames)
        if win.frames:
            errors = np.max([f.residual for f in win.frames], axis=0)
            row.update(max_replay_force_delta_N=errors[:3].max(),
                       max_replay_moment_delta_Nm=errors[3:].max())
        audit.append(row)
        if len(audit) % 96 == 0:
            print(f"Restored {len(audit)} windows", flush=True)
    if len(audit) != 544:
        raise ValueError("incomplete run")
    OUT.mkdir(exist_ok=True, parents=True)
    write_table("inversion_audit.csv", audit)
    print(f"Verified {sum(r['frames_checked'] for r in audit)} physical snapshots, "
          f"{len(audit)} windows, no integration.", flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--studies", type=Path, default=STORE)
    parser.add_argument("--prefixes", type=Path, default=LOCAL)
    args = parser.parse_args()
    collect(args.studies, args.prefixes)
    from .analyze_a3 import analyze
    analyze()
