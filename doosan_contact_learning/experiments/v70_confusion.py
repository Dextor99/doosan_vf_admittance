"""Offline S2/S3 consistency checks and paired geometry/dynamics counts."""
import csv
from hashlib import sha256
from collections import Counter
import numpy as np
from assembly_lab.studies import table
from assembly_lab.v7_height import scene
from .v70_boundary import score, sections, OUT


def read(path):
    with path.open(encoding="utf-8-sig") as f:
        return list(csv.DictReader(f))


def counts(group, pairs):
    c = Counter((float(x)>=.1,ok) for x,ok in pairs if x)
    return dict(group=group,TP=c[True,True],FP=c[True,False],FN=c[False,True],
                TN=c[False,False],exit=len(pairs)-sum(c.values()))


def main():
    rows = read(OUT/"pressure.csv")
    scenarios = {(r["gap"],r["bevel"],r["fraction"],r["az"],r["ratio"]) for r in rows}
    if len(scenarios)!=210 or len(rows)!=210 or sum(int(r["copies"]) for r in rows)!=222:
        raise ValueError("pressure trials incomplete")
    output = []
    for g in "2345":
        for b in "012":
            sub = [r for r in rows if r["gap"]==g and r["bevel"]==b]
            if len(sub)!=(49 if g=="3" else 7) or len({r["prefix"] for r in sub})!=1:
                raise ValueError("snapshot mismatch")
            output.append(counts(f"c{g}-b{b}",[(r["static"],r["result"]=="ok") for r in sub]))
            if (g,b)==("3","1"):
                parts = sections(scene(18,30))
                for i,r in enumerate(sub,1):
                    with np.load(OUT/f"trace_{i:02d}.npz") as f:
                        raw = f["raw"]
                    if (sha256(raw.tobytes()).hexdigest()!=r["sha256"] or
                            sha256(raw[:int(r["fork"])+1].tobytes()).hexdigest()!=r["prefix"] or
                            score(raw,int(r["release"]),parts)["result"]!=r["result"]):
                        raise ValueError(i)
    print("pressure",counts("all",[(r["static"],r["result"]=="ok") for r in rows]),
          Counter(r["result"] for r in rows))
    flat = read(OUT.parent/"height/flat/summary.csv")
    for name in dict.fromkeys(r["method"] for r in flat):
        sub = [r for r in flat if r["method"]==name]
        if len(sub)!=48 or any((r["reason"]=="ok")!=(r["verified"]=="True") for r in sub):
            raise ValueError(name)
        for field in (("target_gap","worst") if name=="V7" else ("target_gap",)):
            output.append(counts(name+"-"+field,[(r[field],r["reason"]=="ok") for r in sub]))
    table(OUT/"confusion.csv",output)


if __name__=="__main__":
    main()
