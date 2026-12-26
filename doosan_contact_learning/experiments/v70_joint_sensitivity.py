"""Reclassify the already-released trajectories at fixed action choices."""
import csv
import sys
from pathlib import Path

from assembly_lab.studies import table


def replay(path):
    output = []
    for folder in (path,path/"extra"):
        with (folder/"summary.csv").open(encoding="utf-8-sig") as stream:
            rows = list(csv.DictReader(stream))
        for name in dict.fromkeys(r["method"] for r in rows):
            trials = [r for r in rows if r["method"]==name]
            if len(trials)!=48 or any(r["reason"] not in ("ok","rim","no_candidate") for r in trials):
                raise ValueError("only validated for this development sweep")
            for threshold in (-.002,0,.1,.25,.5):
                passed = sum(r["reason"]!="no_candidate" and
                             min(float(r["outer"]),float(r["inner"]))>=threshold for r in trials)
                output.append(dict(method=name,threshold_mm=threshold,passed=passed,total=len(trials)))
    table(path/"sensitivity.csv",output)


if __name__=="__main__":
    replay(Path(sys.argv[1]))
