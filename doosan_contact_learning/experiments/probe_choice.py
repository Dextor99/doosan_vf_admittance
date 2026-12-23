"""Matched visible commands and hidden slot displacements, plus paired peg validation."""
from concurrent.futures import ProcessPoolExecutor
import numpy as np
from .active_probe import trial, ROOT, config, save, record_run, _write_json
from .route_b_fork import peg

CFG = ROOT/"configs/probe_choice.json"
PROTOCOL = ROOT/"docs/reviews/20261223_probe_choice_protocol.md"
PATHS = ("early","wait","probe")


def design(cfg):
    rng = np.random.default_rng(cfg["seed"])
    for b in range(cfg["blocks"]):
        common = dict(block=b,family="skew" if b%3==0 else "plain",
                      x=(18+8*(b%2))*1e-6,y=rng.uniform(-12e-6,12e-6),
                      shear=rng.uniform(-25e-6,25e-6),mu=rng.uniform(.13,.30),
                      tool_yaw=rng.uniform(-.002,.002),clearance_m=rng.uniform(.000147,.000153))
        angle = rng.uniform(.0345,.0385)
        for shift in (-1,1):
            for sign in (-1,1):
                yield dict(**common,parent=f"I_{b}_{shift}_{sign}",sign=sign,
                           slot_error=shift*15e-6,offset=sign*angle)


def peg_cases(cfg):
    rng = np.random.default_rng(cfg["seed"]+1)
    for b in range(cfg["peg_blocks"]):
        x,mu = rng.uniform(.00056,.00090),rng.uniform(.275,.375)
        for sign in (-1,1):
            yield dict(name=f"P_{b}_{sign}",block=b,value=sign*x,mu=mu,rep=(mu-.30)/.05)


def simulate(job):
    root,c = job
    if "parent" in c:
        return trial(job,paths=PATHS,extended=True)
    dest = root/c["name"]
    dest.mkdir()
    ep = config("endpoints")["peg"]
    view,first = peg(c,dest,ep,actions=("admittance",))
    action = "minus" if view["xy"][0]>0 else "plus"
    again,late = peg(c,dest,ep,feedback=True,actions=("maintain",action))
    if again!=view or len({r["prefix"] for r in first+late})!=1:
        raise ValueError("peg prefix")
    _write_json(dest/"visible.json",view)
    return [dict(**c,visible_x=view["xy"][0],**r) for r in first+late]


def run():
    with record_run("probe_choice",CFG) as rec:
        (rec.path/"protocol.md").write_bytes(PROTOCOL.read_bytes())
        for name in ("placement","endpoints","path_v53","envelope_v1"):
            _write_json(rec.path/(name+".json"),config(name))
        with ProcessPoolExecutor(9) as pool:
            for name,cases in (("branches",design(rec.parameters)),("peg",peg_cases(rec.parameters))):
                rows = []
                for batch in pool.map(simulate,[(rec.path,c) for c in cases]):
                    rows.extend(batch)
                    save(rec.path/(name+".csv"),rows)
                rec.summary[name] = len(rows)
    print(rec.path)


if __name__=="__main__":
    run()
