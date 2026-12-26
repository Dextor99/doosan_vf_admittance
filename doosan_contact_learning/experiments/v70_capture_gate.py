"""Post-hoc gate-only counterfactual in the 18 D12 development timeouts."""
from concurrent.futures import ProcessPoolExecutor
from functools import partial
from assembly_lab.studies import table
from .v70_capture import OUT,targets,pair

if __name__=="__main__":
    with ProcessPoolExecutor(3) as pool:
        items = [(r,1,.18,3) for r in targets() if r["group"]=="timeout"]
        rows = [r for group in pool.map(partial(pair,gate_off=True),items) for r in group]
    table(OUT/"gate_off.csv",rows)
    print(len(rows))
