"""Recheck changes in outcome and overload timing from paired native archives."""
from collections import Counter
from pathlib import Path
import csv
import sys

import numpy as np

from assembly_lab.protocols import STORE
from assembly_lab.studies import table, file_hash
from .v70_height_audit import check


def summaries(batch):
    with (batch/"summary.csv").open(encoding="utf-8-sig") as stream:
        records = list(csv.DictReader(stream))
    index = {}
    for row in records:
        key = int(row["parent"]),int(row["height"]),row["method"]
        check(key not in index,"duplicate case")
        index[key] = row
    return index


def phase(row):
    if row["common"]:
        return "probe"
    if row["reason"]=="load":
        return "after_release" if int(row["release_index"]) else "before_release"
    return row["reason"]


def compare(first,second,label):
    before,after = summaries(first),summaries(second)
    matched = label in ("level","lateral")
    check(len(after)==(240 if matched else 64),"incomplete pair")
    data = []
    for key,b in after.items():
        a = before[key]
        for r in (a,b):
            check(file_hash(STORE/r["folder"]/"report.json")==r["digest"],"report mismatch")
        row = dict(parent=key[0],height=key[1],method=key[2],before=phase(a),after=phase(b),
                   original=a["folder"],rerun=b["folder"],peak_before=a["peak_n"],peak_after=b["peak_n"])
        if matched:
            for k in ("prefix","goal","turn","dx","dy"):
                check(a.get(k)==b.get(k),(key,k))
            number = ("B4-A","V7","首触方向","按柱高辨向","槽口检查").index(key[2])+1
            baseline = None
            for suffix,r in (("before",a),("after",b)):
                path = STORE/r["folder"] / f"trial_{number:03d}.npz"
                with np.load(path) as trace:
                    release = int(r["release_index"])
                    if label=="lateral":
                        if suffix=="before":
                            baseline = trace["raw"][:release+1] if release else trace["raw"]
                        else:
                            np.testing.assert_array_equal(baseline,trace["raw"][:len(baseline)])
                    if release:
                        row["tilt_"+suffix] = np.hypot(trace["roll_deg"][release],trace["pitch_deg"][release])
                    if phase(r)=="after_release":
                        row["delay_ms_"+suffix] = (len(trace["time_s"])-1-release)*.5
                        row["floor_"+suffix] = trace["floor_N"][-1]
                        row["rim_"+suffix] = trace["rim_normal_N"][-1]
                        row["post_"+suffix] = trace["post_normal_N"][-1]
        data.append(row)
    table(second/"pairs.csv",data)
    for method in dict.fromkeys(r["method"] for r in data):
        group = [r for r in data if r["method"]==method]
        print(label,method,Counter((r["before"],r["after"]) for r in group))


if __name__=="__main__":
    root = Path(sys.argv[1])
    compare(root,root/"staged","feed")
    compare(root/"fresh",root/"flat","level")
    compare(root/"flat",root/"lateral","lateral")
