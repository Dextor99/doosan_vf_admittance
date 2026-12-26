"""Retrospective pre-release gate. Never use body identity as controller input."""
import csv
from collections import Counter

import numpy as np

from assembly_lab.protocols import STORE
from assembly_lab.studies import load_report, table
from .v70_sixd_audit import BASE


def replay():
    out = []
    for name in (BASE/"history/folders.txt").read_text().splitlines():
        folder = STORE/name
        report = load_report(folder)
        for trial in report["rows"]:
            metrics = trial["metrics"]
            r = metrics["release_index"]
            if not r:
                continue
            with np.load(folder/(trial["tag"]+".npz")) as f:
                # 1 ms latency, last available sample at r-2 (0.5 ms step).
                force = f["Fz_N"]
                row = dict(folder=name,method=trial["title"],reason=metrics["reason"],
                           release_index=r,floor_min=float(f["floor_N"][r-299:r+1].min()))
                for stride in (20,10,4,2,1):
                    seen = force[r-2:r-302:-stride]
                    row[f"min_{stride}_steps"] = float(seen.min())
                out.append(row)
    for stride in (20,10,4,2,1):
        print(stride*.5,Counter((r["reason"],r[f"min_{stride}_steps"]<=.1) for r in out))
    table(BASE/"release.csv",out)


if __name__=="__main__":
    replay()
