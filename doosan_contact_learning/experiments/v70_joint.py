"""Reproducible development sweep in the native experiment center."""
from concurrent.futures import ProcessPoolExecutor
from tempfile import mkdtemp
from pathlib import Path

from assembly_lab.design import Design
from assembly_lab.protocols import STORE
from assembly_lab.studies import execute, prepare


def trial(i):
    path = prepare("joint",Design([]),-1,dict(parent=str(i)))
    execute(path)
    return path.name


if __name__=="__main__":
    STORE.mkdir(parents=True,exist_ok=True)
    batch = Path(mkdtemp(prefix="joint_",dir=STORE.parent))
    print(batch,flush=True)
    with ProcessPoolExecutor(6) as pool, (batch/"folders.txt").open("w") as stream:
        for name in pool.map(trial,range(48)):
            print(name,file=stream,flush=True)
    print(batch)
