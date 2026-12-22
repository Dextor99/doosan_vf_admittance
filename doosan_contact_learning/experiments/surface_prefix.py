"""Extend development coverage at the first continuation, keeping the original split."""
from concurrent.futures import ProcessPoolExecutor
from .surface import MENU, restore, save_state, branch
from .recheck import archive
from .records import ROOT, record_run, _write_json
import json
import numpy as np

CONFIG = ROOT/"configs"/"surface_review.json"
PREFIXES = ("ease","nominal","press")


def collect(job):
    src, dest, group = job
    for first in PREFIXES:
        run = restore(src/group)
        np.testing.assert_array_equal(branch(run,first),np.load(src/group/(first+".npy")))
        folder = dest/group/first
        folder.mkdir(parents=True)
        save_state(folder,run.snapshot())
        _write_json(folder/"view.json",run.view())
        for action in MENU:
            trace = branch(restore(folder),action)
            if len(trace)!=400:
                raise ValueError("incomplete continuation")
            np.save(folder/(action+".npy"),trace)
    return len(PREFIXES)*len(MENU)


def run():
    with record_run("surface_prefix",CONFIG) as rec:
        cfg = rec.parameters
        if any(cfg[k] is not False for k in ("training","diagnostic","action_release")):
            raise ValueError("development only")
        src = ROOT/"outputs"/"surface"/cfg["source"]
        archive(src,cfg["source_hash"],"surface")
        jobs = [(src,rec.path,f["group_id"]) for f in json.loads((src/"plan.json").read_bytes())["families"]
                if f["split_role"] in ("model_fit","residual_cal")]
        with ProcessPoolExecutor(max_workers=6) as pool:
            rec.summary.update(branches=sum(pool.map(collect,jobs)),groups=len(jobs),
                               training=False,action_release=False)
    return rec.path


if __name__=="__main__":
    print(run())
