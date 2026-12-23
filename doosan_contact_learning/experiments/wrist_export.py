"""Portable accounting check. Only --export needs local simulation archives."""
import argparse
import csv
from collections import defaultdict
from hashlib import sha256
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT/"docs/evidence/wrist_replication"
RUNS = {
    "wrist_replication/20261223T070143_055893Z_ec41878b733a":
        "7e4dbeade8f5d5153efd04da36f5d9cffb2394e259d8a83aed759df4fd87af83",
    "wrist_review/20261223T070421_292924Z_8cc644a24e50":
        "49e1e8764fbecb1ef6edd6f94d88a9b4d57a91051953670e01f0527d52cded15",
}
FILES = ("branches.csv","parents.csv","rates.csv","contrasts.csv","decisions.csv","protocol.md","config.json")


def digest(data):
    return sha256(data).hexdigest()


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
    if index["runs"]!=RUNS or len(index["traces"])!=144:
        raise ValueError("archive")
    for name in FILES:
        if digest((folder/name).read_bytes().replace(b"\r\n",b"\n"))!=index["files"][name]:
            raise ValueError(name)
    def rows(name):
        with (folder/name).open(encoding="utf8") as f:
            return list(csv.DictReader(f))
    labels = {(r["parent"],r["action"]):r["completed"]=="True" for r in rows("branches.csv")}
    groups = defaultdict(list)
    decisions = rows("decisions.csv")
    n = json.loads((folder/"config.json").read_bytes())["sensor_repeats"]
    if len(labels)!=144 or len(decisions)!=48*7*16:
        raise ValueError("incomplete")
    for r in decisions:
        acts = {a:int(r[a]) for a in ("maintain","plus","minus")}
        score = sum(v*labels[r["parent"],a] for a,v in acts.items())/n
        if sum(acts.values())!=n or score!=float(r["rate"]):
            raise ValueError(r)
        for family in (r["family"],"all"):
            groups[r["profile"],r["method"],family].append(score)
    for r in rows("rates.csv"):
        values = groups.pop((r["profile"],r["method"],r["family"]))
        if abs(sum(values)/len(values)-float(r["rate"]))>1e-12:
            raise ValueError(r)
    if groups:
        raise ValueError("missing rates")
    print("Verified 144 branches, 5376 decision rows and 560 rates")


if __name__=="__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--export",action="store_true")
    if parser.parse_args().export:
        export()
    check()
