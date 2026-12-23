"""Export simulation-only tables and checksums. Never copy hardware records."""
import csv
import hashlib
import json
from pathlib import Path
from collections import Counter

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT/"docs/evidence/9371af3"
BATCHES = dict(info_review="20261223T065344_141859Z_84e56484ca80",
    info_evidence="20261223T065434_271778Z_596e271fc7ea",info_geometry="20261223T064930_938588Z_e20762898f2a",
    info_slot="20261223T065119_181649Z_fd51044a2dd0",info_offset="20261223T065236_237136Z_d9fce4d55f41",
    info_peg="20261223T064904_020622Z_28b2aeadff67",info_surface="20261223T065119_180893Z_f0d3f6706a24")
FILES = dict(info_review="ablation choices matched old_branches parents peg_methods traces",
    info_evidence="checks separation",info_geometry="candidates closed episodes fit",
    info_slot="branches",info_offset="branches",info_peg="branches",info_surface="branches")


def digest(path):
    return hashlib.sha256(path.read_bytes().replace(b"\r\n",b"\n")).hexdigest()


def export():
    OUT.mkdir(parents=True,exist_ok=True)
    manifest = dict(runs=BATCHES,files={},scoring="endpoints_v1 + info_v1")
    for stage,batch in BATCHES.items():
        src = ROOT/"outputs"/stage/batch
        meta = json.loads((src/"manifest.json").read_bytes())
        if meta["status"]!="completed":
            raise ValueError("incomplete run")
        for stem in FILES[stage].split():
            p = src/(stem+".csv")
            if hashlib.sha256(p.read_bytes()).hexdigest()!=meta["artifact_sha256"][p.name]:
                raise ValueError("source changed")
            dest = OUT/((stage if stem=="branches" else stem)+".csv")
            dest.write_bytes(p.read_bytes().replace(b"\r\n",b"\n"))
            manifest["files"][dest.name] = digest(dest)
    (OUT/"index.json").write_text(json.dumps(manifest,indent=2)+"\n")


def check():
    index = json.loads((OUT/"index.json").read_bytes())
    for name,h in index["files"].items():
        if digest(OUT/name)!=h:
            raise ValueError(name)
    def read(stem):
        with (OUT/(stem+".csv")).open(encoding="utf8",newline="") as f:
            return list(csv.DictReader(f))
    keys = lambda rows:{(r["stage"],r["trace"]) for r in rows}
    checks,traces = read("checks"),read("traces")
    if len(checks)!=404 or len(traces)!=404 or len(keys(checks))!=404 or keys(checks)!=keys(traces):
        raise ValueError("trace denominator")
    labels = {(r["stage"],r["trace"]):r["completed"] for r in checks}
    choices = read("choices")
    for c in choices:
        context = c["context"]
        action = c["action"]
        if c["task"]=="P":
            stage = "route_b_fork"
        elif c["task"]=="S":
            stage = "info_surface"
            action += "_"+str(int(context.endswith("sweep")))
        elif context.startswith("mount"):
            stage = "info_offset"
        else:
            stage = "info_slot"
            action += "_"+str(int(context.endswith("retreat")))
        if labels[stage,c["parent"]+"/"+action+".npz"]!=c["completed"]:
            raise ValueError("unmatched policy outcome")
    for row in read("ablation"):
        group = [r for r in choices if all(r[k]==row[k] for k in ("method","context"))]
        if len(group)!=int(row["n"]) or any(sum(r[k]=="True" for r in group)!=int(row[k])
                                       for k in ("changed","gained","lost","completed")):
            raise ValueError("ablation mismatch")
    print("checked",len(checks),"trajectories and",len(choices),"rule decisions")
    print(Counter(r["stage"] for r in traces))


if __name__=="__main__":
    import sys
    if sys.argv[1:]==["--export"]:
        export()
    check()
