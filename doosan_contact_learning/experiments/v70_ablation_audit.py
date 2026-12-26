"""Read-only replay of D13 decisions, delay, release and outcome pairs."""
from collections import Counter
from hashlib import sha256
import numpy as np

from assembly_lab.v7_contact import evaluate
from assembly_lab.studies import table
from policy.v70_continuous import bounds
from .v70_ablation import ACTIONS, MASKS, CASES, OUT, decisions, inputs, disturbance, camera_at
from .v70_confusion import read


def check(condition,key):
    if not condition:
        raise ValueError(key)


def replay(raw,release,fork,noise,h):
    over = np.flatnonzero((np.linalg.norm(raw[:,8:11],axis=1)>12)|
                          (np.linalg.norm(raw[:,11:14],axis=1)>.5))
    if len(over):
        check(over[0]==len(raw)-1,"late stop")
    end = np.arange(fork+20,len(raw),20)
    idx = end[:,None]-2-np.arange(0,20,2)
    measured = raw[idx,8:11]+noise[idx,:3]
    minimum = measured[:,:,2].min(axis=1)
    excess = np.median(np.hypot(measured[:,:,0],measured[:,:,1])-.18*measured[:,:,2],axis=1)
    ready = ((raw[end-2,0]>=raw[fork,0]+2.05)&(abs(raw[end-2,3]-20)<1)&
             (minimum>.1)&(excess<=.2))
    if len(over) and len(end) and end[-1]==over[0]:
        ready[-1] = False
    blocks = np.flatnonzero(np.convolve(ready.astype(int),np.ones(16))==16) if len(end) else []
    check(release==(end[blocks[0]] if len(blocks) else 0),"first eligible release")
    if len(over):
        return "load"
    if not release:
        check(len(raw)==fork+5001,"short trajectory")
        return "timeout"
    q = raw[:,1:8].copy()
    q[:,:3] *= .001
    return evaluate(q,raw[:,-1],release,h)


def audit():
    rows = read(OUT/"results.csv")
    check(len(rows)==528,"batch")
    records = {}
    coverage = []
    for i,h in CASES:
        group = [r for r in rows if (int(r["parent"]),int(r["height"]))==(i,h)]
        with np.load(OUT/f"p{i}_h{h}.npz") as f:
            prefix = f["prefix"]
            digest = sha256(prefix.tobytes()).hexdigest()
            fork = len(prefix)-1
            _,old,err,_ = inputs(i)
            frame = camera_at(i,prefix[fork-60])
            truth = np.r_[prefix[0,1:3],old[2]+err]
            np.testing.assert_allclose(truth[:2],inputs(i)[0],atol=1e-8)
            exact = bounds(truth,ACTIONS,0,0)[0]
            noise = disturbance(2*i+1)
            check(prefix[fork-102,10]+noise[fork-102,2]>.35,"trigger")
            seen = {}
            for item,r in zip(decisions(i,h,prefix),group,strict=True):
                for key,x in item.items():
                    if isinstance(x,float):
                        np.testing.assert_allclose(float(r[key]),x,atol=1e-9)
                    else:
                        check(r[key]==("" if x is None else str(x)),key)
                check(r["prefix"]==digest,"prefix")
                j = item["goal"]
                if j is None:
                    check(r["sha256"]==digest and int(r["steps"])==fork and
                          r["result"]=="exit" and int(r["release"])==0,"exit")
                else:
                    np.testing.assert_allclose(ACTIONS[j],[float(r[k]) for k in ("dx","dy","turn")])
                    if j not in seen:
                        raw = np.vstack((prefix,f[f"a{j}"]))
                        np.testing.assert_allclose(raw[:,0],np.arange(len(raw))*.0005,atol=1e-9)
                        rel = int(r["release"])
                        seen[j] = (sha256(raw.tobytes()).hexdigest(),len(raw)-1,rel,
                                   replay(raw,rel,fork,noise,h))
                    check(seen[j]==(r["sha256"],int(r["steps"]),int(r["release"]),r["result"]),
                          (i,h,j,seen[j],r["result"]))
                source = item["source"]
                ref = {"old":old,"fresh":frame,"none":np.zeros(3)}[source]
                delta = np.linalg.norm(truth[:2]-ref[:2])
                yaw = abs(truth[2]-ref[2])
                covered = delta<=item["radius"]+1e-8 and yaw<=item["span"]+1e-8
                if covered and j is not None:
                    check(exact[j]>=item["r_star"]-1e-8,"invalid lower bound")
                records[i,h,r["mode"],r["mask"]] = (r["goal"],r["result"])
            check(set(f.files)=={"prefix",*(f"a{j}" for j in seen)},"orphan branch")
            coverage.append(dict(parent=i,height=h,branches=len(seen),
                                 distance=np.linalg.norm(frame[:2]-truth[:2]),yaw=abs(frame[2]-truth[2])))
    table(OUT/"coverage.csv",coverage)
    print("physical branches",sum(c["branches"] for c in coverage),"covered",
          sum(c["distance"]<=1.25 and c["yaw"]<=1.25 for c in coverage))
    pairs = []
    for mode in ("C","A"):
        for mask in MASKS:
            subset = [(records[i,h,mode,"full"],records[i,h,mode,mask]) for i,h in CASES]
            print(mode,mask,Counter(b[1] for a,b in subset))
            if mask=="full":
                continue
            pairs.extend(pair_rows(records,mode,mode,mask))
    for mode in ("A","N"):
        pairs.extend(pair_rows(records,"C",mode,"full"))
    table(OUT/"pairs.csv",pairs)
    for name in dict.fromkeys(r["contrast"] for r in pairs):
        sub = [r for r in pairs if r["contrast"]==name]
        print(name,"changed",sum(r["changed"] for r in sub),Counter(r["delta"] for r in sub))


def pair_rows(records,mode,other,mask):
    for i,h in CASES:
        a,b = records[i,h,mode,"full"],records[i,h,other,mask]
        yield dict(contrast=f"{mode} vs {other}/{mask}",parent=i,height=h,
                   selected=a[0],control=b[0],changed=a[0]!=b[0],result=a[1],reference=b[1],
                   delta=int(a[1]=="ok")-int(b[1]=="ok"))


if __name__=="__main__":
    audit()
