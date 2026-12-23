"""Post-hoc test of transport delay versus unchanged physical hold duration."""
from concurrent.futures import ProcessPoolExecutor
from hashlib import sha256
import numpy as np
from .peg_factorial import CFG,World,design,settings,record_run,save
from .factorial_review import ROOT,RUNS,read
from .check_v53 import verify


def batch(job):
    cfg,c,original,root = job
    w = World(settings(cfg,c),c)
    folder = root/c["parent"]
    folder.mkdir()
    rows = []
    for old in original:
        method = old["method"]
        w.continuations.clear()
        t,r = w.run(method)
        if sha256(t.tobytes()).hexdigest()!=old["digest"]:
            raise ValueError("pre-extension trajectory changed")
        before = len(t)
        w.dwell(40,5)
        extended = w.tr[:w.i].copy()
        end = w.score(extended)
        np.savez_compressed(folder/(method+".npz"),trace=extended)
        rows.append(dict(parent=c["parent"],camera_mm=c["camera_mm"],method=method,
                         original=old["reason"],before_ms=before,extra_ms=len(extended)-before,
                         original_depth_mm=-t[-1,2],min_last150_mm=-t[-150:,2].max(),**end))
    return rows


def run():
    name,h = RUNS["stress"]
    src = ROOT/"outputs/peg_factorial_stress"/name
    if sha256((src/"manifest.json").read_bytes()).hexdigest()!=h:
        raise ValueError("archive drift")
    verify(src,"peg_factorial_stress")
    original = read(src/"episodes.csv")
    with record_run("factorial_lag",CFG) as rec:
        jobs = [(rec.parameters,c,[x for x in original if x["parent"]==c["parent"]],rec.path)
                for c in design(rec.parameters,"stress") if c["variant"]=="control"]
        with ProcessPoolExecutor(8) as pool:
            rows = [r for group in pool.map(batch,jobs) for r in group]
        save(rec.path/"lag.csv",rows)
        rec.summary.update(rows=len(rows),completed=sum(r["completed"] for r in rows))
    print(rec.path)


if __name__=="__main__":
    run()
