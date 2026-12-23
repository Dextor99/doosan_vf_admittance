"""Secondary fixed-rule and contact sensitivity checks."""
from concurrent.futures import ProcessPoolExecutor
from .path_v53 import A,CFG,design,rollout
from .records import ROOT,record_run,_write_json
from .peg_dual import save


def run():
    with record_run("path_supplement",CFG) as rec:
        cases = [c for exp,mode,c,_ in design() if exp=="A" and mode=="cycle"]
        jobs = []
        for i,variant in enumerate(("base","fast")):
            for j,u in enumerate((0,80,None)):
                c = dict(cases[8]) if u is None else dict(cases[4],angles=(.72,.96),radius=.4,budget=u)
                jobs.append(("S","cycle",dict(c,case=24+3*i+j,variant=variant),A))
        _write_json(rec.path/"design.json",jobs)
        (rec.path/"protocol.md").write_bytes((ROOT/"docs/reviews/20261223_V53_D2_supplement.md").read_bytes())
        with ProcessPoolExecutor(6) as pool:
            results = list(pool.map(rollout,[(*job,rec.parameters,rec.path) for job in jobs]))
        eps = [ep for batch,_,_ in results for ep in batch]
        save(rec.path/"episodes.csv",eps)
        save(rec.path/"plans.csv",[p for _,plans,_ in results for p in plans])
        rec.summary.update(starts=len(eps),qualified=sum(e["qualified"] for e in eps))
    print(rec.path)


if __name__=="__main__":
    run()
