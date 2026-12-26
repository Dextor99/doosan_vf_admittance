"""Run all registered height studies into a new experiment-center batch."""
from concurrent.futures import ProcessPoolExecutor
from itertools import product
from functools import partial
import argparse
from tempfile import mkdtemp
from pathlib import Path

from assembly_lab.design import Design
from assembly_lab.protocols import STORE
from assembly_lab.studies import execute, prepare


def trial(job,flat=False,lateral=False):
    i,h,feed = job
    config = dict(parent=str(i),height=str(h),feed=feed,
                  tilt="参考调平" if flat else "保留倾角",lateral="启用" if lateral else "关闭")
    folder = prepare("height",Design([]),-1,config)
    execute(folder)
    return folder.name


if __name__=="__main__":
    parser = argparse.ArgumentParser()
    group = parser.add_mutually_exclusive_group()
    group.add_argument("--staged",action="store_true")
    group.add_argument("--flat",action="store_true")
    group.add_argument("--fresh",action="store_true")
    group.add_argument("--lateral",action="store_true")
    args = parser.parse_args()
    staged = args.staged
    jobs = product(range(16),(20,) if staged else (20,30,40),("H20 分段" if staged else "原轨迹",))
    if args.fresh or args.flat or args.lateral:
        jobs = ((i,h,"H20 分段" if h==20 else "原轨迹") for i,h in product(range(16,32),(20,30,40)))
    STORE.mkdir(parents=True,exist_ok=True)
    batch = Path(mkdtemp(prefix="height_",dir=STORE.parent))
    print(batch,flush=True)
    with ProcessPoolExecutor(6) as pool, (batch/"folders.txt").open("w") as stream:
        for name in pool.map(partial(trial,flat=args.flat or args.lateral,lateral=args.lateral),jobs):
            print(name,file=stream,flush=True)
    print(batch)
