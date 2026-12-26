"""A1 replay checks, historical cohort matching and paired factorial tables."""
from collections import Counter
from itertools import product
from hashlib import sha256
import numpy as np
from assembly_lab.studies import table
from .v70_capture import targets, read, OUT, D12, score, sections, scene


def check(condition,message):
    if not condition:
        raise ValueError(message)


def verify(row):
    outcome = row["result"]
    if outcome=="load":
        check(float(row["peak_N"])>12 or float(row["peak_Nm"])>.5,"stop")
    else:
        check(float(row["peak_N"])<=12 and float(row["peak_Nm"])<=.5,"missed stop")
    if not int(row["release"]):
        check(outcome in ("load","timeout"),"missing release")
        if outcome=="timeout":
            check(int(row["steps"])-int(row["fork"])==5000,"budget")
    if outcome not in ("load","timeout"):
        check(int(row["steps"])-int(row["release"])==300,"window")
        stable = float(row["min_support"])>.1 and float(row["depth"])<=1 and float(row["slip"])<=1
        precise = stable and min(float(row["wall"]),float(row["bore"]))>=.1
    else:
        stable = precise = False
    check(stable==(row["seated"]=="True") and precise==(row["precise"]=="True"),"indicators")


def metrics(block):
    return dict(n=len(block),seated=sum(r["seated"]=="True" for r in block),
                precise=sum(r["precise"]=="True" for r in block),
                **{k:sum(r["result"]==k for r in block) for k in
                   ("load","rim","post","timeout","unsupported","depth","slip")})


def main():
    cases = targets()
    rows = read(OUT/"factorial.csv")+read(OUT/"sensitivity.csv")
    expected = {(case["key"],b,m,k,3) for case,b,m,k in product(cases,[0,1,2],[.05,.18,.30],[1,4])}
    expected.update((c["key"],1,.18,k,t) for c,k,t in product(cases,[1,4],[2,4]))
    index = {(r["key"],int(r["bevel"]),float(r["mu"]),int(r["kp"]),int(r["tau"])):r for r in rows}
    check(set(index)==expected and len(index)==len(rows),"incomplete")
    baseline = [r for r in read(D12/"pressure.csv") if r["bevel"]=="1"]
    flat = {"f"+r["parent"]+"_"+r["height"]+"_"+r["goal"]:r
            for r in read(D12.parent/"height/flat/summary.csv") if r["reason"]=="rim"}
    for case in cases:
        key = case["key"]
        old = index[key,1,.18,4,3]
        check(old["group"]==old["result"]==case["group"],key)
        if key.startswith("s"):
            check(old["sha256"]==baseline[int(key[1:])-1]["sha256"],key)
        else:
            ref = flat[key]
            check(old["release"]==ref["release_index"],key)
            for a,b in (("wall","wall"),("bore","hole"),("peak_N","peak_n"),("last_z","final_z_mm")):
                np.testing.assert_allclose(float(old[a]),float(ref[b]),atol=1e-8)
    for (key,b,m,k,t),r in index.items():
        verify(r)
        check(r["prefix"]==index[key,b,m,4,t]["prefix"],"unequal stiffness prefix")
        if key in ("s01","s06") and b==1 and m==.18:
            with np.load(OUT/f"{key}_k{k}_t{t}.npz") as f:
                raw = f["raw"]
            check(sha256(raw.tobytes()).hexdigest()==r["sha256"],"digest")
            check(score(raw,int(r["release"]),sections(scene(18,30)))["result"]==r["result"],"replay")
    extra = read(OUT/"gate_off.csv")
    check({(r["key"],int(r["kp"])) for r in extra}==
          {(c["key"],k) for c in cases if c["group"]=="timeout" for k in (1,4)}
          and len(extra)==36,"gate coverage")
    gates = []
    for row in extra:
        verify(row)
        ref = index[row["key"],1,.18,int(row["kp"]),3]
        check(ref["prefix"]==row["prefix"],"gate prefix")
        gates.append(dict(key=row["key"],kp=row["kp"],on=ref["result"],off=row["result"],
                          last_support_on=ref["min_support"],last_excess_on=ref["max_excess"],
                          support_off=row["min_support"],wall_off=row["wall"]))
    table(OUT/"gate_pairs.csv",gates)
    print(Counter((r["kp"],r["on"],r["off"]) for r in gates))
    summary = []
    for group,b,m,t in product(("ok","timeout","rim"),(0,1,2),(.05,.18,.30),(2,3,4)):
        if t!=3 and (b!=1 or m!=.18):
            continue
        keys = [c["key"] for c in cases if c["group"]==group]
        for k in (4,1):
            sub = [index[key,b,m,k,t] for key in keys]
            control = [index[key,b,m,4,t] for key in keys]
            change = Counter((a["precise"],z["precise"]) for a,z in zip(control,sub))
            summary.append(dict(group=group,bevel=b,mu=m,tau=t,kp=k,**metrics(sub),
                                gains=change["False","True"],losses=change["True","False"]))
    table(OUT/"summary.csv",summary)
    print("verified",len(index),"fixed targets",len(cases))
    for r in summary:
        if r["bevel"]==1 and r["mu"]==.18 and r["tau"]==3:
            print(r)


if __name__=="__main__":
    main()
