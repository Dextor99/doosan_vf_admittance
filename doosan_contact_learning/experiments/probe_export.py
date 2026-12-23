"""Offline check of both choices and their physical endpoints."""
import argparse
from collections import defaultdict
import csv
import json
from .wrist_export import ROOT, digest

OUT = ROOT/"docs/evidence/active_probe"
RUNS = {
    "active_probe/20261223T070850_252366Z_b5566fff7034":
        "c1be928d06014d84a83c0129aab0881a547759e5e7cfbd24d39c65c7068301c4",
    "probe_review/20261223T070945_374805Z_6a7b53a3dec5":
        "2a224b501acc49158fdfc402199f5847e7a8b6255232df853698b2cb18941387"
}
FILES = ("config.json","branches.csv","protocol.md","decisions.csv","rates.csv","contrasts.csv")


def export():
    index = dict(runs=RUNS,files={},traces={})
    OUT.mkdir(parents=True,exist_ok=True)
    for run,key in RUNS.items():
        folder = ROOT/"outputs"/run
        manifest = (folder/"manifest.json").read_bytes()
        if digest(manifest)!=key:
            raise ValueError(run)
        for name,expected in json.loads(manifest)["artifact_sha256"].items():
            data = (folder/name).read_bytes()
            if digest(data)!=expected:
                raise ValueError(name)
            if name.endswith(".npz"):
                index["traces"][name] = expected
            if name in FILES:
                clean = data.replace(b"\r\n",b"\n")
                (OUT/name).write_bytes(clean)
                index["files"][name] = digest(clean)
    (OUT/"index.json").write_text(json.dumps(index,indent=2)+"\n")


def check(folder=OUT):
    index = json.loads((folder/"index.json").read_bytes())
    if index["runs"]!=RUNS or len(index["traces"])!=288:
        raise ValueError("archive")
    for name in FILES:
        if digest((folder/name).read_bytes().replace(b"\r\n",b"\n"))!=index["files"][name]:
            raise ValueError(name)

    def rows(name):
        with (folder/name).open(encoding="utf8") as f:
            return list(csv.DictReader(f))

    paths = [p+"_"+a for p in ("wait","probe") for a in ("maintain","plus","minus")]
    branches = {(r["parent"],r["path"]+"_"+r["action"]):r for r in rows("branches.csv")}
    n = json.loads((folder/"config.json").read_bytes())["sensor_repeats"]
    decisions = rows("decisions.csv")
    lookup = {(r["parent"],r["profile"],r["method"]):float(r["rate"]) for r in decisions}
    if len(branches)!=288 or len(lookup)!=len(decisions) or len(lookup)!=48*7*13:
        raise ValueError("incomplete")
    groups = defaultdict(list)
    for r in decisions:
        counts = [int(r[p]) for p in paths]
        table = [branches[r["parent"],p] for p in paths]
        if min(counts)<0 or sum(counts)!=n or sum(counts[3:])/n!=float(r["probe"]):
            raise ValueError(r)
        for field,key in (("completed","rate"),("overload","overload"),("violation","violation")):
            value = sum(c for c,b in zip(counts,table) if b[field]=="True")/n
            if value!=float(r[key]):
                raise ValueError(key)
        base = lookup[r["parent"],r["profile"],"fixed"]
        if float(r["rate"])-base!=float(r["gain"])-float(r["loss"]):
            raise ValueError("gain/loss")
        for f in ("all",r["family"]):
            groups[r["profile"],r["method"],f].append(r)
    rates = rows("rates.csv")
    for r in rates:
        group = groups.pop((r["profile"],r["method"],r["family"]))
        for key in r.keys()-{"profile","method","family"}:
            if abs(sum(float(x[key]) for x in group)/len(group)-float(r[key]))>1e-12:
                raise ValueError(key)
    if groups or len(rates)!=455:
        raise ValueError("rates")
    print("Verified 288 branches, 4368 decision rows and 455 summaries")


if __name__=="__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--export",action="store_true")
    if parser.parse_args().export:
        export()
    check()
