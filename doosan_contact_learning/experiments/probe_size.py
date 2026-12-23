"""New parent groups, identical prefixes for early execution and three probing targets."""
from concurrent.futures import ProcessPoolExecutor
import numpy as np
from .active_probe import trial, ROOT, config, save, record_run, _write_json

CFG = ROOT/"configs/probe_size.json"
PROTOCOL = ROOT/"docs/reviews/20261223_probe_size_protocol.md"


def design(cfg):
    rng = np.random.default_rng(cfg["seed"])
    for b in range(cfg["blocks"]):
        common = dict(block=b,family="skew" if b%3==0 else "plain",
                      x=rng.uniform(16e-6,26e-6),y=rng.uniform(-12e-6,12e-6),
                      shear=rng.uniform(-25e-6,25e-6),mu=rng.uniform(.13,.30),
                      tool_yaw=rng.uniform(-.002,.002),clearance_m=rng.uniform(.000146,.000154))
        angle = rng.uniform(.034,.039)
        dx = rng.uniform(8e-6,19e-6)
        for shift in (-1,1):
            for sign in (-1,1):
                yield dict(**common,parent=f"size_{b}_{shift}_{sign}",sign=sign,
                           slot_error=shift*dx,offset=sign*angle)


def simulate(job):
    root,c,targets = job
    return trial((root,c),paths=["early",*targets],extended=True)


def run():
    with record_run("probe_size",CFG) as rec:
        (rec.path/"protocol.md").write_bytes(PROTOCOL.read_bytes())
        for name in ("placement","endpoints"):
            _write_json(rec.path/(name+".json"),config(name))
        cases = list(design(rec.parameters))
        jobs = [(rec.path,c,rec.parameters["targets_um"]) for c in cases]
        rows = []
        with ProcessPoolExecutor(9) as pool:
            for batch in pool.map(simulate,jobs):
                rows.extend(batch)
                save(rec.path/"branches.csv",rows)
        rec.summary.update(parents=len(cases),branches=len(rows))
    print(rec.path)


if __name__=="__main__":
    run()
