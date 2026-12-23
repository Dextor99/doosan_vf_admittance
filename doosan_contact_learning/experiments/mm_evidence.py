"""Offline aggregation. --export also verifies local trajectory archives."""
import argparse
from collections import defaultdict
import csv
from hashlib import sha256
import json
from math import sin,cos,sqrt
from pathlib import Path
from statistics import mean

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT/"docs/evidence/mm_v54"
RUNS = {
    "mm_paired/20261223T082359_702832Z_9ba98e0c9c54":"51160e04abecdfdc53eeff37930fe6b8d6bf8947b6abc689f6e4808e14cc308b",
    "mm_control/20261223T082543_793813Z_22fd32c7c2b6":"34d6d29ebe010ad9cb343ff4040b767455a94f7318be398616839bf7e44796b6",
    "mm_lateral/20261223T082934_696899Z_5d58b9f66770":"746ad04cb27f3735a4d5daf54f8d1f8748025142e7568962e6f9617f1a2e23ff",
    "mm_surface/20261223T082454_837301Z_61cc25b0b8b4":"72ec1c90b528bf97c188428f0145360ed51e8b1dcc0e94a60880735f2a332d86"
}


def read(path):
    with path.open(encoding="utf8",newline="") as f:
        return list(csv.DictReader(f))


def save(path,rows):
    with path.open("w",encoding="utf8",newline="") as f:
        writer = csv.DictWriter(f,fieldnames=list(dict.fromkeys(k for row in rows for k in row)),lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)


def legacy():
    groups = defaultdict(list)
    for r in read(ROOT/"docs/evidence/probe_size/branches.csv"):
        if r["path"]!="early":
            groups[r["parent"],r["path"]].append(r)
    rows = []
    for (parent,x),items in groups.items():
        r = items[0]
        if len(items)!=3 or len({(i["contact"],i["sense_bad"],i["decision"]) for i in items})!=1:
            raise ValueError(parent)
        a = float(r["offset"])+float(r["tool_yaw"])
        d = 2000*(cos(a)-1+sqrt(3)*abs(sin(a)))+float(x)+1e6*(float(r["slot_error"])-float(r["clearance_m"]))
        rows.append(dict(parent=parent,target_um=x,delta_um=float(x)-float(r["x"])*1e6,over_um=d,
            predicted_contact=d>0,contact=r["contact"],predicted_bad=d>30,bad=r["sense_bad"]))
    return rows


def aggregate(rows):
    base = {r["parent"]:r["completed"]=="True" for r in rows if r["method"]=="vision"}
    groups = defaultdict(list)
    keys = set()
    for r in rows:
        key = r["parent"],r["method"]
        if key in keys:
            raise ValueError(key)
        keys.add(key)
        group = r.get("axis") or ("yaw" if float(r["yaw"]) else "aligned")
        for profile in (r["profile"],"all"):
            groups[r["task"],group,profile,r["camera_mm"],r["method"]].append(r)
    result = []
    for (task,group,p,mm,method),items in sorted(groups.items()):
        def avg(k):
            values = [float(r[k]) for r in items if r.get(k)]
            return mean(values) if values else ""
        pairs = [(base[r["parent"]],r["completed"]=="True") for r in items]
        result.append(dict(task=task,group=group,profile=p,camera_mm=mm,method=method,
            resets=len({r["parent"] for r in items}),starts=len(items),completed=sum(b for a,b in pairs),
            rescued=sum(b and not a for a,b in pairs),lost=sum(a and not b for a,b in pairs),
            overload=sum(r["reason"]=="load" for r in items),timeout=sum(r["reason"]=="timeout" for r in items),
            wrong=sum(r.get("wrong")=="True" for r in items) if task!="S" else "",
            probes=sum(r.get("probe")=="True" for r in items) if task!="S" else "",
            time_s=avg("time_s"),peak_n=avg("peak_n"),impulse_ns=avg("impulse_ns"),
            loss_s=avg("loss_s"),coverage=avg("coverage"),rmse_n=avg("rmse_n")))
    return result


def digest(path):
    return sha256(path.read_bytes()).hexdigest()


def export():
    import numpy as np
    OUT.mkdir(parents=True,exist_ok=True)
    rows,paired = [],{}
    index = dict(runs=RUNS,files={},traces={})
    for run,expected in RUNS.items():
        root = ROOT/"outputs"/run
        if digest(root/"manifest.json")!=expected:
            raise ValueError(run)
        meta = json.loads((root/"manifest.json").read_bytes())
        if meta["status"]!="completed":
            raise ValueError(run)
        for name,h in meta["artifact_sha256"].items():
            if digest(root/name)!=h:
                raise ValueError(name)
            if name.endswith(".npz"):
                index["traces"][run+"/"+name] = h
        extra = run.startswith("mm_control")
        if extra:
            save(OUT/"sensitivity.csv",read(root/"sensitivity.csv"))
        else:
            (OUT/"config.json").write_bytes((root/"config.json").read_bytes())
        for r in read(root/("controls.csv" if extra else "episodes.csv")):
            parent,method = r["parent"],r["method"]
            if r["task"]=="S" or run.startswith("mm_lateral"):
                file = parent+"_"+method+".npz"
            else:
                file = parent+"/"+r["trace"]+".npz"
            with np.load(root/file) as data:
                t = data["trace"]
            if not np.isfinite(t).all():
                raise ValueError(file)
            r["archive"] = run+"/"+file
            if r["task"]!="S":
                if sha256(t.tobytes()).hexdigest()!=r["digest"] or sha256(t[:620].tobytes()).hexdigest()!=r["prefix"]:
                    raise ValueError(file)
                if not float(r["last_sample_ms"])<=float(r["arrival_ms"])<float(r["decision_ms"]):
                    raise ValueError("future")
                np.testing.assert_allclose(np.linalg.norm(t[:,6:9],axis=1).max(),float(r["peak_n"]))
                samples = np.flatnonzero(t[:,18]==4)
                if len(samples):
                    a,b = t[samples[0]-1],t[samples[-1]]
                    r.update(start_x=a[0],start_y=a[1],end_x=b[0],end_y=b[1],
                             actual_move_mm=np.linalg.norm(b[:2]-a[:2]),
                             commanded_mm=np.linalg.norm(b[3:5]-a[3:5]))
                r["approach_peak_n"] = np.linalg.norm(t[:620,6:9],axis=1).max()
                r["motion_end"] = r["reason"]
                delay = round(float(r["arrival_ms"])-float(r["last_sample_ms"]))
                r["sensed_fz"] = t[619,14]-t[delay:delay+100:5,14].mean()
                r["probe_end"] = "not_selected"
                if r["probe"]=="True":
                    end = round(float(r["decision_ms"]))
                    r["probe_end"] = ("load" if end==len(t) and r["reason"]=="load" else
                                      "travel" if float(r["probe_mm"])>=2-1e-9 else "feedback")
                    r["probe_elapsed_ms"] = end-620
                    r["probe_tool_mm"] = t[619,2]-t[end-1,2]
                    if method in ("probe_left","probe_right"):
                        r["probe_tool_mm"] = abs(t[619,0]-t[end-1,0])
                        crosses = np.flatnonzero((t[620:end,8]>=3)|(np.linalg.norm(t[620:end,6:8],axis=1)>=1.5))
                    else:
                        crosses = np.flatnonzero(t[620:end,8]>=3)
                    if len(crosses):
                        start = 620+int(crosses[0])
                        r["stop_lag_ms"] = end-start
                        r["stop_over_mm"] = (abs(t[start:end,0]-t[start,0]).max() if method in ("probe_left","probe_right")
                                                 else t[start,2]-t[start:end,2].min())
                if method=="vision":
                    paired[parent] = t[:620].copy()
                if method in ("adaptive","force_adaptive","probe_left","probe_right"):
                    np.testing.assert_array_equal(t[:620],paired[parent])
            else:
                np.testing.assert_allclose(t[:,3].max(),float(r["peak_n"]))
                r.update(camera_sample_ms=0,camera_arrival_ms=40,
                         force_delay_ms=10 if r["profile"]=="base" else 30,
                         force_period_ms=5,first_control_ms=650 if method!="vision" else "")
            rows.append(r)
    pairs = []
    for name,t in paired.items():
        r = next(x for x in rows if x["parent"]==name)
        if int(r["azimuth"])>=4:
            continue
        other = name.rsplit("_",2)
        other[1] = str(int(other[1])+4)
        u = paired["_".join(other)]
        # Before the earliest rim approach at 420 ms, neither side can see the sign.
        np.testing.assert_allclose(t[:380],u[:380],atol=1e-11,rtol=0)
        np.testing.assert_array_equal(t[:,3:6],u[:,3:6])
        pairs.append(dict(first=name,mirror="_".join(other),before_max=float(abs(t[:380]-u[:380]).max()),
                          force_x=t[-1,12],mirror_fx=u[-1,12],moment_y=t[-1,16],mirror_my=u[-1,16]))
    save(OUT/"episodes.csv",rows)
    save(OUT/"pairs.csv",pairs)
    save(OUT/"rates.csv",aggregate(read(OUT/"episodes.csv")))
    save(ROOT/"docs/3bc4a50_probe_scale_audit.csv",legacy())
    for name in ("episodes.csv","pairs.csv","rates.csv","sensitivity.csv","config.json"):
        index["files"][name] = digest(OUT/name)
    (OUT/"index.json").write_text(json.dumps(index,indent=2)+"\n")


def check():
    index = json.loads((OUT/"index.json").read_bytes())
    if index["runs"]!=RUNS:
        raise ValueError("run changed")
    for name,expected in index["files"].items():
        if sha256((OUT/name).read_bytes().replace(b"\r\n",b"\n")).hexdigest()!=expected:
            raise ValueError(name)
    rows = read(OUT/"episodes.csv")
    if len(rows)!=3656 or any(r["archive"] not in index["traces"] for r in rows):
        raise ValueError("trajectory index")
    actual = [{k:str(v) for k,v in r.items()} for r in aggregate(rows)]
    if actual!=read(OUT/"rates.csv"):
        raise ValueError("rates")
    old = legacy()
    if len(old)!=144 or sum(str(r["predicted_bad"])==r["bad"] for r in old)!=141:
        raise ValueError("legacy audit")
    print(len(rows),"policy rows,",len(index["traces"]),"trajectory files,",len(actual),"summary rows")


if __name__=="__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--export",action="store_true")
    if parser.parse_args().export:
        export()
    check()
