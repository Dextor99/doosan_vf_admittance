"""Export minimal decision windows and re-evaluate them without local outputs."""
import argparse
import csv
import hashlib
from pathlib import Path
import numpy as np

from assembly_lab.protocols import STORE
from assembly_lab.studies import table,load_report
from assembly_lab.v7_joint import disturbance
from policy.v70_signature import classify
from .v70_continuous import BASE

OUT = BASE/"signature"


def extract():
    windows = []
    for group in ("","staged","flat"):
        path = BASE/"height"/group
        with (path/"summary.csv").open(encoding="utf-8-sig") as stream:
            for row in csv.DictReader(stream):
                if row["method"]!="B4-A" or (not group and row["height"]=="20"):
                    continue
                folder = STORE/row["folder"]
                report = load_report(folder)
                if hashlib.sha256((folder/"report.json").read_bytes()).hexdigest()!=row["digest"]:
                    raise ValueError(folder)
                i,h = int(row["parent"]),int(row["height"])
                ticks = report["extra"]["fork"]+np.arange(-102,0,20)
                with np.load(folder/"trial_001.npz") as f:
                    raw = f["raw"]
                    samples = raw[ticks][:,[9,10,11,13,14,15]]+disturbance(2*i+1)[ticks]
                    poses = raw[ticks,3:8]
                    loads = np.c_[f["rim_normal_N"][ticks],f["post_normal_N"][ticks]]
                    truth = raw[0,1:3]
                    np.testing.assert_allclose(samples[:,2],f["obs_Fz_N"][ticks+2])
                with np.load(folder/"menu.npz") as saved:
                    np.testing.assert_array_equal(saved["samples"],samples)
                windows.append((i,h,samples,poses,loads,truth,ticks))
    if len(windows)!=96:
        raise ValueError("incomplete development windows")
    np.savez_compressed(OUT/"windows.npz",**dict(zip(
        ("parent","height","samples","poses","loads","truth","ticks"),map(np.array,zip(*windows)))))


def main():
    with np.load(OUT/"windows.npz") as f:
        arrays = {k:f[k] for k in f.files}
    rows = []
    for i,h,w,p,loads,xy,ticks in zip(*(arrays[k] for k in
            ("parent","height","samples","poses","loads","truth","ticks"))):
        direction,ix,details = classify(w,p,h)
        present = loads[ix].max(axis=0)>.2
        observed = ("none","rim","post","mixed")[int(present[0])+2*int(present[1])]
        error = None
        if direction is not None:
            error = float(np.degrees(np.arccos(np.clip(-xy@direction/np.linalg.norm(xy),-1,1))))
        rows.append(dict(parent=i,height=h,sample_ms=ticks[ix[-1]]*.5,frames=len(ix),
                         **details,observed=observed,error_deg=error,
                         covered=error is not None and error<=25 and 2.5<=np.linalg.norm(xy)<=6.5))
    if {(r["parent"],r["height"]) for r in rows}!={(i,h) for i in range(32) for h in (20,30,40)}:
        raise ValueError("missing parent")
    table(OUT/"windows.csv",rows)
    for group in (False,True):
        for h in (20,30,40):
            sub=[r for r in rows if (r["parent"]>=16)==group and r["height"]==h]
            used=[r for r in sub if r["error_deg"] is not None]
            print("tilt",group,h,"post windows",sum(r["observed"]=="post" for r in sub),
                  "used",len(used),"not-post",sum(r["observed"]!="post" for r in used),
                  "covered",sum(r["covered"] for r in used),
                  "max angle",max((r["error_deg"] for r in used),default=None))


if __name__=="__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--extract",action="store_true")
    if parser.parse_args().extract:
        extract()
    main()
