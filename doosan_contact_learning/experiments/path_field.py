"""Offline field preparation and residual analysis. No device API."""
import argparse
import csv
from pathlib import Path
import random
import numpy as np
from .path_calibration import field_check
from .path_v53 import CFG,A
from .records import ROOT,record_run
from .check_v53 import read
from .peg_dual import save

BASE = "block sample arrival adoption decision effect position_error arm angle_error_rad execution_error"
CHANNELS = "tip_m angle_rad force_n moment_nm impulse_ns duration_s".split()
HEADER = BASE.split()+["date","mount","part","phase","sample_id","instrument","calibration","video",
                        "host_target_m","internal_target_m","feedback_m","stop","missing"]+[
                        p+k for k in CHANNELS for p in ("pred_","ref_")]


def analyze(rows):
    if not rows:
        raise ValueError("no observations")
    groups = {"fit":set(),"check":set()}
    cases = set()
    checked = []
    for row in rows:
        if row["phase"] not in groups or not all(row[k].strip() for k in HEADER if k not in ("stop","missing","video") and not row["missing"]):
            raise ValueError("incomplete record or invalid phase")
        key = row["block"],row["sample_id"]
        if not all(key) or key in cases:
            raise ValueError("duplicate or missing sample ID")
        cases.add(key)
        groups[row["phase"]].add((row["date"],row["mount"],row["part"]))
        item = dict(block=key[0],sample_id=key[1],phase=row["phase"],missing=row["missing"],stop=row["stop"])
        if not row["missing"]:
            item.update(field_check([row])[0])
            for k in CHANNELS:
                item[k] = float(row["pred_"+k])-float(row["ref_"+k])
            item["host_internal_m"] = float(row["host_target_m"])-float(row["internal_target_m"])
            item["internal_feedback_m"] = float(row["internal_target_m"])-float(row["feedback_m"])
            if not np.isfinite([item[k] for k in CHANNELS+["host_internal_m","internal_feedback_m"]]).all():
                raise ValueError("invalid residual")
        checked.append(item)
    if groups["fit"] & groups["check"]:
        raise ValueError("date/mount/part reused across fit and check")
    return checked


def run(source=None):
    with record_run("path_field",CFG) as rec:
        with (rec.path/"template.csv").open("w") as file:
            csv.writer(file).writerow(HEADER)
        rng = random.Random(532023)
        order = []
        # Example balanced order only, not a sample size recommendation.
        methods = list(A)
        rng.shuffle(methods)
        for i in range(len(methods)):
            order.extend(dict(block=i,sequence=j,method=m,reset_required=True)
                         for j,m in enumerate(methods[i:]+methods[:i]))
        save(rec.path/"order_example.csv",order)
        rec.summary.update(verified_channels=sum(bool(r["verified_resolution"]) for r in read(ROOT/"docs/fixture_measurements.csv")),
                           field_rows=0,action_release=False)
        if source:
            rows = analyze(read(source))
            save(rec.path/"residuals.csv",rows)
            rec.summary.update(field_rows=len(rows),missing=sum(bool(r["missing"]) for r in rows),
                               late=sum(not r.get("causal",True) for r in rows))
    print(rec.path)


if __name__=="__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--source",type=Path)
    run(parser.parse_args().source)
