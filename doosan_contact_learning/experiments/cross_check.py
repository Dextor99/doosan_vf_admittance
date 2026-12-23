"""Portable I and S paired counts; verify raw files on --export."""
import argparse
from hashlib import sha256
import json
from .factorial_review import ROOT,OUT,read,save,ok,group

RUNS = {
    "yaw":("20261223T085716_462700Z_19b2b855c4ff","f8b21d4ae98163d7803cf6f930b1d3f5d2fee0c0dcb78a1f7d6d8399eaaac874"),
    "surface":("20261223T085751_396379Z_b3b65435ef54","91c09d68a6c757e1f160d2722e2e0649adb8ac4f8cfc3a75b37155aa29ed5735")
}


def counts():
    results = []
    for task,(folder,h) in RUNS.items():
        rows = read(OUT/(task+".csv"))
        for (parent,),items in group(rows,"parent").items():
            r = items[0]
            if task=="yaw":
                if len(items)!=3 or len({x["prefix"] for x in items})!=1:
                    raise ValueError(parent)
                menu = {x["turn"]:x for x in items}
                choices = dict(hold=menu["0"],positive=menu["6"],negative=menu["-6"],
                               visual=menu[r["visual"]],torque=menu[r["torque"]])
                base = choices["hold"]
                label = r["yaw_deg"]
            else:
                choices = {x["method"]:x for x in items}
                if len(choices)!=4:
                    raise ValueError(parent)
                base = choices["vision"]
                label = r["kind"]+"_"+r["camera_mm"]
            for name,x in choices.items():
                if float(x["arrival_ms"])>float(x["decision_ms"]):
                    raise ValueError("future observation")
                results.append(dict(task=task,parent=parent,condition=label,method=name,completed=ok(x),
                                    gain=int(ok(x)>ok(base)),loss=int(ok(x)<ok(base)),peak_n=float(x["peak_n"]),
                                    time_s=float(x["time_s"]),impulse_ns=float(x["impulse_ns"])))
    if len(results)!=496:
        raise ValueError("incomplete")
    return results


def export():
    import numpy as np
    OUT.mkdir(exist_ok=True,parents=True)
    index = dict(runs=RUNS,files={},traces={})
    for task,(folder,h) in RUNS.items():
        src = ROOT/"outputs"/("cross_"+task)/folder
        raw = (src/"manifest.json").read_bytes()
        if sha256(raw).hexdigest()!=h:
            raise ValueError(task)
        for name,expected in json.loads(raw)["artifact_sha256"].items():
            if sha256((src/name).read_bytes()).hexdigest()!=expected:
                raise ValueError(name)
            if name.endswith(".npz"):
                index["traces"][name] = expected
        rows = read(src/(task+".csv"))
        for r in rows:
            name = r["parent"]+"_"+r.get("turn",r.get("method"))+".npz"
            with np.load(src/name) as data:
                t = data["trace"]
                if task=="yaw":
                    if sha256(t[:1200].tobytes()).hexdigest()!=r["prefix"]:
                        raise ValueError("yaw fork")
                    peak = np.linalg.norm(t[:,8:11],axis=1).max()
                    done = all(r[k]=="True" for k in ("held","legal","stable")) and r["load"]=="False"
                else:
                    scan = data["scan"]
                    peak = max(np.linalg.norm(t[:,3:5],axis=1).max(),scan[:,2].max())
                    valid = (abs(scan[:,2]-3)<=1)&(abs(scan[:,7])<=2)
                    done = valid.sum()>=2375 and len(scan)==2500 and peak<=12
                if abs(peak-float(r["peak_n"]))>1e-10 or done!=ok(r):
                    raise ValueError(name)
        save(OUT/(task+".csv"),rows)
    save(OUT/"cross_pairs.csv",counts())
    for name in ("yaw.csv","surface.csv","cross_pairs.csv"):
        index["files"][name] = sha256((OUT/name).read_bytes()).hexdigest()
    (OUT/"cross_index.json").write_text(json.dumps(index,indent=2)+"\n")


def check():
    meta = json.loads((OUT/"cross_index.json").read_bytes())
    if meta["runs"]!={k:list(v) for k,v in RUNS.items()} or len(meta["traces"])!=400:
        raise ValueError("index")
    for name,h in meta["files"].items():
        if sha256((OUT/name).read_bytes().replace(b"\r\n",b"\n")).hexdigest()!=h:
            raise ValueError(name)
    if [{k:str(v) for k,v in r.items()} for r in counts()]!=read(OUT/"cross_pairs.csv"):
        raise ValueError("scores")
    print("Verified 144 yaw branches, 256 surface runs and 496 paired choices")


if __name__=="__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--export",action="store_true")
    if parser.parse_args().export:
        export()
    check()
