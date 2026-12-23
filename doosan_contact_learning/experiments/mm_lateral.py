"""Exploratory lateral probes on the existing D-part starts. Keep fixed yaw."""
from concurrent.futures import ProcessPoolExecutor
from hashlib import sha256
import numpy as np
from .mm_control import SOURCE, verify, read
from .mm_paired import CFG,World,design,save,record_run


def job(args):
    cfg,c,folder,prefix = args
    w = World(cfg,c)
    rows = []
    for method in ("probe_left","probe_right"):
        tr,r = w.run(method)
        if sha256(tr[:w.k].tobytes()).hexdigest()!=prefix:
            raise ValueError("prefix")
        path = folder/(c["parent"]+"_"+method+".npz")
        np.savez_compressed(path,trace=tr)
        dot = r["move_x"]*c["error_x"]+r["move_y"]*c["error_y"]
        rows.append(dict(**c,**r,prefix=prefix,trace=method,digest=sha256(tr.tobytes()).hexdigest(),
                         wrong=dot>1e-8,unknown=not (r["move_x"] or r["move_y"])))
    return rows


def run():
    verify(SOURCE,"mm_paired")
    prefixes = {x["parent"]:x["prefix"] for x in read(SOURCE/"episodes.csv")}
    with record_run("mm_lateral",CFG) as rec:
        jobs = [(rec.parameters,c,rec.path,prefixes[c["parent"]]) for c in design(rec.parameters) if c["task"]=="I"]
        with ProcessPoolExecutor(8) as pool:
            rows = [r for group in pool.map(job,jobs) for r in group]
        save(rec.path/"episodes.csv",rows)
        rec.summary.update(episodes=len(rows))
    print(rec.path)


if __name__=="__main__":
    run()
