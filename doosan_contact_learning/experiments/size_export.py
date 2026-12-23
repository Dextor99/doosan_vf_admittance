"""Rebuild and independently recount the registered probe size tables."""
import argparse
from collections import defaultdict
import csv
import json
from math import isclose
from .wrist_export import ROOT, digest

OUT = ROOT/"docs/evidence/probe_size"
RUNS = {
    "probe_size/20261223T074332_356345Z_0065e98551c9":"3412a1410cb9020c35e3efdac366bd2a30ec23e16014b5794ad40cff693e7384",
    "size_review/20261223T074618_434201Z_5924c74343de":"cc3e0c5d693f19a0fcbffd00b2673887df796945c4ba9af4e7565f83974ccae8"
}
FILES = ("config.json","branches.csv","protocol.md","geometry.csv","decisions.csv","rates.csv","contrasts.csv")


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
    if index["runs"]!=RUNS or len(index["traces"])!=576:
        raise ValueError("archive")
    for name in FILES:
        if digest((folder/name).read_bytes().replace(b"\r\n",b"\n"))!=index["files"][name]:
            raise ValueError(name)

    def rows(name):
        with (folder/name).open(encoding="utf8") as f:
            return list(csv.DictReader(f))

    cfg = json.loads((folder/"config.json").read_bytes())
    paths = ["early",*map(str,cfg["targets_um"])]
    actions = ("maintain","plus","minus")
    n = cfg["sensor_repeats"]
    branches = {(r["parent"],r["path"],r["action"]):r for r in rows("branches.csv")}
    groups = defaultdict(list)
    decisions = rows("decisions.csv")
    if len(branches)!=576 or len(decisions)!=10080:
        raise ValueError("incomplete menu")
    for r in decisions:
        total = 0
        sums = defaultdict(float)
        for p in paths:
            items = [branches[r["parent"],p,a] for a in actions]
            possible = any(b["completed"]=="True" for b in items)
            for a,b in zip(actions,items):
                count = int(r[p+"_"+a])
                if count<0:
                    raise ValueError("negative count")
                total += count
                sums["probe"] += count*(p!="early")
                sums["empty"] += count*(not possible)
                sums["wrong"] += count*(possible and b["completed"]!="True")
                sums["rate"] += count*(b["completed"]=="True")
                for k in ("sense_bad","contact","overload","violation","time_ms","impulse_ns","until_ns"):
                    sums[k] += count*(b[k]=="True" if b[k] in ("True","False") else float(b[k]))
        if total!=n or any(not isclose(v/n,float(r[k]),abs_tol=1e-12) for k,v in sums.items()):
            raise ValueError(r)
        groups[r["profile"],r["level"],r["method"]].append(r)
    rates = {}
    for r in rows("rates.csv"):
        key = r["profile"],r["level"],r["method"]
        group = groups.pop(key)
        if len(group)!=48 or len({x["parent"] for x in group})!=48:
            raise ValueError(key)
        for k in sums:
            if abs(sum(float(x[k]) for x in group)/48-float(r[k]))>1e-10:
                raise ValueError(k)
        rates[key] = r
    if groups or len(rates)!=210:
        raise ValueError("missing rates")
    for r in rows("contrasts.csv"):
        p,l,k = r["profile"],r["level"],r["metric"]
        diff = float(rates[p,l,r["method"]][k])-float(rates[p,l,r["baseline"]][k])
        if abs(diff-float(r["delta"]))>1e-10:
            raise ValueError("delta")
    print("Verified 576 branches, 10080 decisions and 210 summaries")


if __name__=="__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--export",action="store_true")
    if parser.parse_args().export:
        export()
    check()
