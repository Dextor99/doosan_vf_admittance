"""Recheck prior aggregates, new peg loads, probe sensitivity and local measurement limits."""
from collections import Counter
import numpy as np
from .choice_review import (ROOT,CFG,SOURCE,KEYS,design,read,save,score,aggregate,record_run,
                            verify,metrics,DECIDE,FORK)
from .active_probe import config
from .measurability import LEGACY
from .identify import checked

SMALL = ROOT/"outputs/choice_amplitude/20261223T073741_239114Z_c0acf4484b61"
EVIDENCE = ROOT/"docs/evidence"


def prior():
    folder = EVIDENCE/"active_probe"
    bad = {(r["parent"],r["path"]+"_"+r["action"]):r["completed"]!="True"
           for r in read(folder/"branches.csv")}
    failed = Counter()
    for r in read(folder/"decisions.csv"):
        if r["method"]=="active" and r["profile"]=="combined":
            for k in KEYS[3:]:
                if bad[r["parent"],k]:
                    failed[k.split("_")[0]] += int(r[k])
    return dict(failed)


def peg_stats():
    old = EVIDENCE/"9371af3"
    choices = {r["parent"]:r["vision"] for r in read(old/"parents.csv") if r["task"]=="P"}
    rows = []
    def add(batch,name,method,r,i,p):
        rows.append(dict(batch=batch,parent=name,method=method,completed=r["completed"],
                         time_s=float(r["time_s"]),impulse_mNs=i,peak_mN=p))
    for r in read(old/"info_peg.csv"):
        key = r["name"]
        if r["group"]=="feedback" and r["action"] in ("maintain",choices[key]):
            add("old",key,"hold" if r["action"]=="maintain" else "center",r,
                float(r["impulse"])*1000,float(r["resistance_max_n"])*1000)
    for r in read(old/"peg_methods.csv"):
        if r["method"]=="continuous":
            add("old",r["parent"],"direct",r,float(r["impulse_mNs"]),float(r["peak_n"])*1000)
    for r in read(SOURCE/"peg.csv"):
        with np.load(SOURCE/r["name"]/(r["action"]+".npz")) as data:
            t = data["trace"]
        i = np.linalg.norm(t[:-1,15:17],axis=1).sum()*.25
        p = t[:,17].max()*1000
        np.testing.assert_allclose([i,p],[float(r["impulse"])*1000,float(r["resistance_max_n"])*1000])
        method = dict(admittance="direct",maintain="hold").get(r["action"],"center")
        add("new",r["name"],method,r,i,p)
    return rows


def measurement():
    key = "results/offset_baseline_20261112.csv"
    static = [float(r["mx_nm"]) for r in read(checked(LEGACY/key,config("measurability")["history"][key]))
              if r["group"]=="baseline"]
    path = ROOT.parent/"doosan_ft_calibration_cpp"
    comp = read(path/"output/ft20_run02_model.txt.compensated.csv")
    raw = read(path/"data/ft20_run02.csv")
    if len(raw)!=20 or len(comp)!=len(raw):
        raise ValueError("pose records")
    for r,c in zip(raw,comp):
        if abs(float(r["stamp_s"])-float(c["stamp_s"]))>.0001 or abs(float(r["mx"])-float(c["mx_raw"]))>1e-8:
            raise ValueError("pose match")
    residual = [float(c["mx_comp"])*1e6 for c in comp if c["split"]=="valid"]
    return dict(static=len(static),levels=len(set(np.round(static,6))),valid=len(residual),
                validation_mx_rms_uNm=float(np.mean(np.square(residual))**.5),
                verified=sum(bool(r["verified_resolution"]) for r in read(ROOT/"docs/fixture_measurements.csv")))


def run():
    verify(SOURCE,"probe_choice")
    verify(SMALL,"choice_amplitude")
    with record_run("choice_check",CFG) as rec:
        cfg = rec.parameters
        save(rec.path/"peg_pairs.csv",peg_stats())
        rec.summary.update(previous=prior(),measurement=measurement())
        rows = []
        for j,c in enumerate(design(cfg)):
            ts,table = [],[]
            for key in KEYS:
                folder = SMALL if key.startswith("probe") else SOURCE
                with np.load(folder/c["parent"]/(key+".npz")) as f:
                    t = f["trace"]
                k = FORK if key.startswith("early") else DECIDE
                if key.endswith("maintain"):
                    ts.append(t[:k].copy())
                np.testing.assert_array_equal(t[:FORK],ts[0][:FORK])
                np.testing.assert_array_equal(t[:k],ts[-1])
                table.append(metrics(t,config("placement"),config("endpoints")["placement"],
                                     decision=k,clearance_m=c["clearance_m"],extra=True))
            rows.extend(score(c,j,cfg,ts,table))
        rates,_ = aggregate(rows,cfg)
        save(rec.path/"smaller_rates.csv",rates)
        save(rec.path/"smaller_decisions.csv",rows)
    print(rec.path)


if __name__=="__main__":
    run()
