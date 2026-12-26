"""Read-only cross-batch comparison and independent replay of the direction gate."""
from pathlib import Path
import csv
from collections import Counter

import numpy as np

from assembly_lab.design import ROOT
from assembly_lab.protocols import STORE, settings
from assembly_lab.studies import file_hash, load_report
from .v70_sixd import cases, verify

BASE = ROOT/"docs/V70/work/sixd"


def batch(folder, count):
    with (folder/"summary.csv").open(encoding="utf-8-sig") as stream:
        summary = list(csv.DictReader(stream))
    names = (folder/"folders.txt").read_text().splitlines()
    if len(names)!=len(set(names)) or len(names)!=count:
        raise ValueError("parent count")
    index = 0
    for config, name in zip(cases(),names):
        path = STORE/name
        report = load_report(path)
        if settings("sixd",{"gate":"10 ms", **report["study"]["params"]})!=settings("sixd",dict(config,gate="10 ms")):
            raise ValueError("configuration mismatch")
        rows = verify(path)
        for row in rows:
            if {k:str(v) for k,v in row.items()}!=summary[index]:
                raise ValueError(("summary mismatch",index))
            index += 1
        yield path,report
    if index!=len(summary):
        raise ValueError("extra rows")


def check():
    original = list(batch(BASE,34))
    updated = list(batch(BASE/"history",58))
    counts = Counter()
    for i,(path,report) in enumerate(updated):
        cfg = report["study"]["params"]
        fork = report["extra"]["fork"]
        if len(report["rows"])!=4:
            raise ValueError(path)
        with np.load(path/"trial_001.npz") as f:
            # Decision sees only samples from 1 ms before each controller tick.
            samples = f["raw"][fork-102:fork-1:20]
        active = samples[1:][samples[1:,11]>.2]
        history = len(active)<3
        if history:
            active = samples[:1]
        delta = np.zeros(2)
        if samples[0,11]<=.35:
            raise ValueError("trigger")
        if (samples[0] if history else samples[-1])[3]>=45:
            fx,fy,fz,mx,my = np.median(active[:,[9,10,11,13,14]],axis=0)
            lever = np.array([-1000*my-20*fx,1000*mx-20*fy])/fz
            axis = abs(lever).argmax()
            if abs(lever[axis])>=8:
                delta[axis] = np.sign(lever[axis])*4
        for j,row in enumerate(report["rows"]):
            m = row["metrics"]
            if j==3:
                np.testing.assert_array_equal(delta,[m["dx"],m["dy"]])
            if i<len(original) and j<3:
                name = row["tag"]+".npz"
                with np.load(original[i][0]/name) as a,np.load(path/name) as b:
                    for key in ("qpos","raw","floor_N","released"):
                        np.testing.assert_array_equal(a[key],b[key])
            counts[cfg["offset"],cfg["mu"],row["title"],m["reason"]] += 1
    print("Verified 102 original traces, 232 follow-up traces and 58 direction decisions")
    for k,n in sorted(counts.items()):
        print(*k,n)


if __name__=="__main__":
    check()
