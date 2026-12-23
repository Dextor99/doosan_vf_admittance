"""Portable verification without MuJoCo, device files or local run folders."""
import argparse
from collections import defaultdict
import csv
import json
from math import isclose
from .wrist_export import ROOT, digest

OUT = ROOT/"docs/evidence/probe_choice"
RUNS = {
    "probe_choice/20261223T073526_128566Z_64d8161e90a9":"837d6b259b00a131c65ed76fbccb203318b54ce6b1e219ab7569ceb83edd8da2",
    "choice_review/20261223T073648_569038Z_4598ebdad779":"a45c0b29650ec566b23d1fa059d23f7d3464bd6fe43e766c25e8f5c1613e34e8",
    "choice_amplitude/20261223T073741_239114Z_c0acf4484b61":"1cdeead06bed3b6e96f582c2cdf3fd1ff1a2422055f038b8e8adea62589317dd",
    "choice_check/20261223T073837_351132Z_e31e1aae7076":"624b6c796220b9bd02659bf3d30deb10d0196c9e1a7689037d22609378c457f1"
}
FILES = ("config.json","branches.csv","protocol.md","parents.csv","decisions.csv","rates.csv",
         "contrasts.csv","peg.csv","peg_pairs.csv","smaller.csv","smaller_rates.csv","smaller_decisions.csv")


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
                index["traces"][run+"/"+name] = expected
            if name in FILES:
                clean = data.replace(b"\r\n",b"\n")
                (OUT/name).write_bytes(clean)
                index["files"][name] = digest(clean)
    (OUT/"index.json").write_text(json.dumps(index,indent=2)+"\n")


def check(folder=OUT):
    index = json.loads((folder/"index.json").read_bytes())
    if index["runs"]!=RUNS or len(index["traces"])!=624:
        raise ValueError("archive")
    for name in FILES:
        if digest((folder/name).read_bytes().replace(b"\r\n",b"\n"))!=index["files"][name]:
            raise ValueError(name)

    def rows(name):
        with (folder/name).open(encoding="utf8") as f:
            return list(csv.DictReader(f))

    paths = [p+"_"+a for p in ("early","wait","probe") for a in ("maintain","plus","minus")]
    n = json.loads((folder/"config.json").read_bytes())["sensor_repeats"]
    table = {}
    for prefix,source,size in (("","branches.csv",432),("smaller_","smaller.csv",144)):
        additions = {(r["parent"],r["path"]+"_"+r["action"]):r for r in rows(source)}
        if len(additions)!=size:
            raise ValueError(source)
        table.update(additions)
        groups = defaultdict(list)
        decisions = rows(prefix+"decisions.csv")
        if len(decisions)!=10080:
            raise ValueError("incomplete")
        for r in decisions:
            counts = [int(r[p]) for p in paths]
            labels = [table[r["parent"],p] for p in paths]
            if min(counts)<0 or sum(counts)!=n or sum(counts[6:])/n!=float(r["probe"]):
                raise ValueError("menu")
            for key in ("completed","overload","violation","time_ms","impulse_ns","until_ns"):
                vals = [b[key]=="True" if b[key] in ("True","False") else float(b[key]) for b in labels]
                value = sum(c*v for c,v in zip(counts,vals))/n
                if not isclose(value,float(r["rate" if key=="completed" else key]),abs_tol=1e-12):
                    raise ValueError(key)
            for name,which in (("skip_fail",range(6)),("probe_fail",range(6,9))):
                if sum(counts[i] for i in which if labels[i]["completed"]=="False")/n!=float(r[name]):
                    raise ValueError(name)
            groups[r["profile"],r["level"],r["method"]].append(r)
        for r in rows(prefix+"rates.csv"):
            group = groups.pop((r["profile"],r["level"],r["method"]))
            if len({x["parent"] for x in group})!=48:
                raise ValueError("parents")
            for key in r.keys()-{"profile","level","method"}:
                if abs(sum(float(x[key]) for x in group)/len(group)-float(r[key]))>1e-10:
                    raise ValueError(key)
        if groups:
            raise ValueError("rates")
    print("Verified 624 trace entries, 20160 decision rows and 420 summaries")


if __name__=="__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--export",action="store_true")
    if parser.parse_args().export:
        export()
    check()
