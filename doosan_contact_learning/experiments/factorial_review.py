"""Reconstruct outcomes, pairing and direction-cluster uncertainty for the frozen peg batches."""
import argparse
import csv
from collections import defaultdict
from hashlib import sha256
import json
from pathlib import Path
from statistics import mean

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT/"docs/evidence/peg_factorial"
RUNS = {
    'main': ('20261223T085325_498081Z_521570c746bf', '48741da917dee3b38dcba7076c5a39922d6545eaa28d01982737a9d73c564b15'),
    'stress': ('20261223T085415_191771Z_3167f57eb01b', '01480ed33972ce5efac125ae8d3c7ecaed6f9428b2dcb9698639d6b1d4904d28'),
    'numeric': ('20261223T085447_318048Z_599230d2dfe6', 'b0b969a129a2af84824ab946752723158a6bd7813aa04a9d5ff5860a77eedbfe'),
}
PAIRS = (("moment","current"),("moment4","current4"),("history","filtered"),
         ("long","filtered4"),("moment4","moment"),("long","history"),
         ("history","moment"),("long","moment4"),("active","adaptive"),("probe","adaptive"))


def read(path):
    with path.open(encoding="utf8",newline="") as f:
        return list(csv.DictReader(f))


def save(path,rows):
    with path.open("w",encoding="utf8",newline="") as f:
        writer = csv.DictWriter(f,fieldnames=list(rows[0]),lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)


def ok(r):
    return int(r["completed"]=="True")


def group(rows,*keys):
    groups = defaultdict(list)
    for row in rows:
        groups[tuple(row[k] for k in keys)].append(row)
    return groups


def summarize(rows,batch):
    lookup = {(r["parent"],r["method"]):r for r in rows}
    if len(lookup)!=len(rows):
        raise ValueError("duplicate key")
    results = []
    for (variant,mm,method),items in group(rows,"variant","camera_mm","method").items():
        base = [lookup[r["parent"],"vision"] for r in items]
        numeric = ("time_s","impulse_ns","peak_n","progress_mm","stall_s","tracking_mm")
        result = dict(batch=batch,variant=variant,camera_mm=mm,method=method,n=len(items),
            completed=sum(map(ok,items)),rescued=sum(ok(x)>ok(y) for x,y in zip(items,base)),
            lost=sum(ok(x)<ok(y) for x,y in zip(items,base)),
            overload=sum(x["reason"]=="load" for x in items),timeout=sum(x["reason"]=="timeout" for x in items),
            wrong=sum(x["wrong"]=="True" for x in items),probes=sum(x["probe"]=="True" for x in items),
            flips=sum(ok(x)!=ok(lookup[x["geometry"]+"_"+{"main":"first","stress":"baseline","numeric":"original"}[batch],method]) for x in items))
        result.update({k:mean(float(r[k]) for r in items) for k in numeric})
        result.update({k:max(float(r[k]) for r in items) for k in ("pen_mm","throat_pen_mm","deep_pen_mm")})
        results.append(result)
    return results


def compare(rows):
    import numpy as np
    rng = np.random.default_rng(6600)
    draws = rng.integers(8,size=(4000,8))
    pairs = []
    for (mm,),items in group(rows,"camera_mm").items():
        if mm=="0":
            continue
        by_parent = {k[0]:{x["method"]:x for x in v} for k,v in group(items,"parent").items()}
        for a,b in PAIRS:
            for metric in ("completed","load","time_s","impulse_ns"):
                def value(r):
                    if metric=="completed":
                        return ok(r)
                    if metric=="load":
                        return int(r["reason"]=="load")
                    return float(r[metric])
                diff = [(int(j[a]["block"]),value(j[a])-value(j[b])) for j in by_parent.values()]
                blocks = np.array([mean(v for block,v in diff if block==i) for i in range(8)])
                low,high = np.quantile(blocks[draws].mean(axis=1),[.025,.975])
                pairs.append(dict(camera_mm=mm,method=a,baseline=b,metric=metric,
                    n=len(diff),higher=sum(v>0 for _,v in diff),lower=sum(v<0 for _,v in diff),
                    delta=blocks.mean(),lo=low,hi=high))
    return pairs


def menus(rows):
    results = []
    for (parent,),items in group(rows,"parent").items():
        count = sum(map(ok,items))
        first = items[0]
        results.append(dict(parent=parent,geometry=first["geometry"],camera_mm=first["camera_mm"],
            variant=first["variant"],completed=count,methods=len(items),
            traces=len({r["digest"] for r in items}),
            outcome="all" if count==len(items) else "none" if count==0 else "mixed"))
    return results


def audit(src,rows,cfg,batch):
    import numpy as np
    from .peg_factorial import design,settings,extra
    cases = {c["parent"]:c for c in design(cfg,batch)}
    groups = group(rows,"parent")
    if {k[0] for k in groups}!=set(cases):
        raise ValueError("design changed")
    for (parent,),items in groups.items():
        case = cases[parent]
        dt = settings(cfg,case)["dt_ms"]*.001
        k = round(.620/dt)
        prefix = None
        for (name,),aliases in group(items,"trace").items():
            with np.load(src/parent/(name+".npz")) as data:
                t = data["trace"]
            if t.shape[1]!=22 or not np.isfinite(t).all():
                raise ValueError(name)
            if prefix is None:
                prefix = sha256(t[:k].tobytes()).hexdigest()
            digest = sha256(t.tobytes()).hexdigest()
            f = np.linalg.norm(t[:,6:9],axis=1)
            torque = np.linalg.norm(t[:,9:12],axis=1)
            limits = cfg["controller"]
            violation = (f>limits["max_n"])|(torque>limits["max_nm"])
            if violation[:-1].any():
                raise ValueError("late cutoff")
            n = settings(cfg,case)["P"].get("segments",32)
            theta = (np.arange(n)+.5)*2*np.pi/n
            xy = t[:,:2]+[case["error_x"],case["error_y"]]
            outside = (xy@np.stack([np.cos(theta),np.sin(theta)])).max(axis=1)-(12-10*np.cos(np.pi/n))
            z = -t[:,2]
            legal = not np.any((z>case["chamfer_mm"]+1)&(outside>1))
            hold = round(.15/dt)
            held = np.all((z[-hold:]>=15)&(outside[-hold:]<=1)&(z[-hold:]-case["chamfer_mm"]>=12))
            done = legal and held and not violation.any() and len(t)*dt<6
            values = dict(**extra(t,case,dt),peak_n=f.max(),peak_nm=torque.max(),
                          time_s=len(t)*dt,impulse_ns=f.sum()*dt,depth_mm=z[-1])
            for r in aliases:
                if (r["digest"]!=digest or r["prefix"]!=prefix or sha256(t[:k].tobytes()).hexdigest()!=prefix
                    or any(str(v)!=r[key] for key,v in case.items()) or done!=ok(r)
                    or bool(violation.any())!=(r["reason"]=="load")
                    or not float(r["last_sample_ms"])<=float(r["arrival_ms"])<float(r["decision_ms"])):
                    raise ValueError((parent,name))
                np.testing.assert_allclose([r[key]=="True" if key=="entered" else float(r[key]) for key in values],list(values.values()),atol=1e-10,rtol=0)


def export():
    OUT.mkdir(exist_ok=True,parents=True)
    index = dict(runs=RUNS,files={},traces={})
    rates = []
    for batch,(folder,expected) in RUNS.items():
        src = ROOT/"outputs"/("peg_factorial_"+batch)/folder
        raw = (src/"manifest.json").read_bytes()
        if sha256(raw).hexdigest()!=expected:
            raise ValueError(batch)
        meta = json.loads(raw)
        if meta["status"]!="completed":
            raise ValueError("not finished")
        for name,h in meta["artifact_sha256"].items():
            if sha256((src/name).read_bytes()).hexdigest()!=h:
                raise ValueError(name)
            if name.endswith(".npz"):
                index["traces"][batch+"/"+name] = h
        rows = read(src/"episodes.csv")
        audit(src,rows,meta["parameters"],batch)
        save(OUT/(batch+".csv"),rows)
        rates.extend(summarize(rows,batch))
        if batch=="main":
            save(OUT/"contrasts.csv",compare(rows))
            save(OUT/"menus.csv",menus(rows))
            (OUT/"config.json").write_bytes((src/"config.json").read_bytes())
            (OUT/"protocol.md").write_bytes((src/"protocol.md").read_bytes())
    lag = ROOT/"outputs/factorial_lag/20261223T085534_616898Z_a2a44f1088a7"
    raw = (lag/"manifest.json").read_bytes()
    if sha256(raw).hexdigest()!="9c6bf5193c2d54a364b9044cdd4d118f3675c7f7f97a00d274e8c07d256cbb85":
        raise ValueError("lag manifest")
    for name,h in json.loads(raw)["artifact_sha256"].items():
        if sha256((lag/name).read_bytes()).hexdigest()!=h:
            raise ValueError(name)
    save(OUT/"lag.csv",read(lag/"lag.csv"))
    index["lag_source"] = lag.name
    save(OUT/"rates.csv",rates)
    for name in ("lag.csv","main.csv","stress.csv","numeric.csv","rates.csv","contrasts.csv","menus.csv","config.json","protocol.md"):
        index["files"][name] = sha256((OUT/name).read_bytes()).hexdigest()
    (OUT/"index.json").write_text(json.dumps(index,indent=2)+"\n")


def check():
    meta = json.loads((OUT/"index.json").read_bytes())
    if meta["runs"]!={k:list(v) for k,v in RUNS.items()}:
        raise ValueError("run mismatch")
    for name,h in meta["files"].items():
        if sha256((OUT/name).read_bytes().replace(b"\r\n",b"\n")).hexdigest()!=h:
            raise ValueError(name)
    rates = []
    for batch,count in (("main",2400),("stress",1008),("numeric",320)):
        rows = read(OUT/(batch+".csv"))
        if len(rows)!=count or any(f"{batch}/{r['parent']}/{r['trace']}.npz" not in meta["traces"] for r in rows):
            raise ValueError(batch)
        rates.extend(summarize(rows,batch))
        if batch=="main":
            if [{k:str(v) for k,v in r.items()} for r in menus(rows)]!=read(OUT/"menus.csv"):
                raise ValueError("menu")
    if [{k:str(v) for k,v in r.items()} for r in rates]!=read(OUT/"rates.csv"):
        raise ValueError("rates")
    original = {(x["parent"],x["method"]):x for x in read(OUT/"stress.csv") if x["variant"]=="control"}
    for row in read(OUT/"lag.csv"):
        old = original.pop((row["parent"],row["method"]))
        if old["reason"]!=row["original"] or int(row["extra_ms"])!=(0 if old["reason"]=="load" else 40):
            raise ValueError("lag pair")
    if original:
        raise ValueError("missing lag pairs")
    print("100 main geometries, 3728 method rows,",len(rates),"summaries verified")


if __name__=="__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--export",action="store_true")
    if parser.parse_args().export:
        export()
    check()
