"""Batch and audit native assembly_lab six-axis studies, preserving every trial."""
from concurrent.futures import ProcessPoolExecutor
from itertools import product
from pathlib import Path
from tempfile import mkdtemp
import sys

import numpy as np

from assembly_lab.design import ROOT, Design
from assembly_lab.protocols import STORE
from assembly_lab.studies import prepare, execute, load_report, table, file_hash
from assembly_lab.v7_contact import NAMES, evaluate


def cases():
    for direction, offset, yaw in product(NAMES, (1,3,5), (-5,5)):
        base = dict(direction=direction,offset=offset,yaw=yaw)
        yield base
        if offset==5:
            yield dict(base,roll=.5,pitch=-.5,yaw_error=1,mu=.30,tau=5)
    for yaw in (-5,5):
        yield dict(offset=0,yaw=yaw)


    for direction, offset, yaw in product(NAMES, (2,4,6), (-5,5)):
        yield dict(direction=direction,offset=offset,yaw=yaw)


def simulate(config):
    folder = prepare("sixd", Design([]), -1, {"gate":"10 ms", **config})
    execute(folder)
    return folder


def verify(folder):
    report = load_report(folder)
    cfg = report["study"]["params"]
    fork = report["extra"]["fork"]
    prefix = None
    rows = []
    for trial in report["rows"]:
        metrics = trial["metrics"]
        with np.load(folder/(trial["tag"]+".npz")) as data:
            raw = data["raw"]
            if prefix is None:
                prefix = raw[:fork+1]
            np.testing.assert_array_equal(prefix,raw[:fork+1])
            np.testing.assert_allclose(raw[:,0],np.arange(len(raw))*.0005,atol=1e-10)
            np.testing.assert_allclose(raw[:,1:4],data["qpos"][:,:3]*1000)
            w = raw[:,[9,10,11,13,14,15]]
            if len(report["extra"]["observations"]):
                np.testing.assert_array_equal(w[fork-82:fork-1:20],report["extra"]["observations"])
            release = np.flatnonzero(data["released"])
            overload = np.flatnonzero((np.linalg.norm(w[:,:3],axis=1)>12) |
                                      (np.linalg.norm(w[:,3:],axis=1)>.5))
            if len(overload):
                if overload[0]!=len(raw)-1 or metrics["reason"]!="load":
                    raise ValueError("load stop")
            elif len(release):
                r = release[0]-1
                if (r!=metrics["release_index"] or len(release)!=300 or
                        evaluate(data["qpos"],data["floor_N"],r)!=metrics["reason"]):
                    raise ValueError("release")
            elif metrics["reason"] not in ("timeout","no_trigger"):
                raise ValueError("missing release")
        rows.append(dict(folder=folder.name,report_sha256=file_hash(folder/"report.json"),
                         **cfg,method=trial["title"],**metrics))
    if len(rows) not in (3,4):
        raise ValueError("incomplete parent")
    return rows


if __name__=="__main__":
    if len(sys.argv)==2:
        batch = Path(sys.argv[1])
        folders = [STORE/name for name in (batch/"folders.txt").read_text().splitlines()]
    else:
        STORE.mkdir(parents=True,exist_ok=True)
        batch = Path(mkdtemp(prefix="sixd_batch_",dir=STORE.parent))
        print(batch,flush=True)
        with ProcessPoolExecutor(5) as pool:
            folders = list(pool.map(simulate,cases()))
        (batch/"folders.txt").write_text("".join(p.name+"\n" for p in folders))
    rows = [r for p in folders for r in verify(p)]
    if (len(folders),len(rows)) not in ((34,102),(58,232)):
        raise ValueError("incomplete batch")
    table(batch/"summary.csv",rows)
    print(batch)
