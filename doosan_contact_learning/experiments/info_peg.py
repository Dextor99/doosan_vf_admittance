"""Equal dwell and correction, depth vs force triggers, second-stage rescue."""
from concurrent.futures import ProcessPoolExecutor
from .route_b_fork import config,design,peg
from .records import ROOT,record_run,_write_json
from .peg_dual import save

CFG = ROOT/"configs/info_v53.json"
PROTOCOL = ROOT/"docs/reviews/20261223_info_protocol.md"


def batch(job):
    c,root = job
    rows = []
    for group,trigger,feedback,actions in (
            ("feedback","force",True,("minus","maintain","plus","unload")),
            ("depth","depth",False,("maintain","plus","minus")),
            ("direct","force",False,("advance",))):
        dest = root/c["name"]/group
        dest.mkdir(parents=True)
        view,eps = peg(c,dest,config("endpoints")["peg"],trigger=trigger,feedback=feedback,actions=actions)
        _write_json(dest/"visible.json",view)
        rows.extend(dict(**c,group=group,**r) for r in eps)
    return rows


def run():
    with record_run("info_peg",CFG) as rec:
        (rec.path/"protocol.md").write_bytes(PROTOCOL.read_bytes())
        jobs = [(c,rec.path) for c in design(config("route_b_fork")) if c["task"]=="P"]
        with ProcessPoolExecutor(8) as pool:
            rows = [r for batch_rows in pool.map(batch,jobs) for r in batch_rows]
        save(rec.path/"branches.csv",rows)
        rec.summary.update(starts=len(rows))
    print(rec.path)


if __name__=="__main__":
    run()
