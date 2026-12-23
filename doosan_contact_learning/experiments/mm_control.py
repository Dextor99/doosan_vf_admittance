"""Post hoc same-action controls, integration sensitivity, and actual displacement logs."""
from concurrent.futures import ProcessPoolExecutor
from hashlib import sha256
from pathlib import Path
import numpy as np
from .mm_paired import CFG,ROOT,World,design,save,record_run
from .check_v53 import read,verify

SOURCE = ROOT/"outputs/mm_paired/20261223T082359_702832Z_9ba98e0c9c54"


def compare(job):
    cfg,c,root,previous = job
    w = World(cfg,c)
    prefix = sha256(w.tr[:w.k].tobytes()).hexdigest()
    if prefix!=previous["vision"]["prefix"]:
        raise ValueError("initial state mismatch")
    folder = root/c["parent"]
    folder.mkdir()
    rows,checks = [],[]
    for m in ("adaptive","force_adaptive"):
        tr,r = w.run(m)
        digest = sha256(tr.tobytes()).hexdigest()
        np.savez_compressed(folder/(m+".npz"),trace=tr)
        dot = r["move_x"]*c["error_x"]+r["move_y"]*c["error_y"]
        rows.append(dict(**c,**r,prefix=prefix,trace=m,digest=digest,wrong=dot>1e-8,
                         unknown=not (r["move_x"] or r["move_y"])))
    if c["task"]=="P" and c["block"]==0 and c["profile"]=="base":
        fine = World(dict(cfg,dt_ms=.5),c)
        for name in ("vision","current","history","active"):
            _,r = fine.run(name)
            old = previous[name]
            checks.append(dict(parent=c["parent"],method=name,original=old["completed"],
                               fine=r["completed"],peak_delta=r["peak_n"]-float(old["peak_n"]),
                               time_delta=r["time_s"]-float(old["time_s"])))
    return rows,checks


def run():
    verify(SOURCE,"mm_paired")
    with record_run("mm_control",CFG) as rec:
        lookup = {}
        for r in read(SOURCE/"episodes.csv"):
            lookup.setdefault(r["parent"],{})[r["method"]] = r
        jobs = [(rec.parameters,c,rec.path,lookup[c["parent"]]) for c in design(rec.parameters)]
        with ProcessPoolExecutor(8) as pool:
            result = list(pool.map(compare,jobs))
        for i,name in enumerate(("controls","sensitivity")):
            save(rec.path/(name+".csv"),[r for pair in result for r in pair[i]])
    print(rec.path)


if __name__=="__main__":
    run()
