"""Matched rerun of the release gate at 1 ms instead of 10 ms."""
from concurrent.futures import ProcessPoolExecutor
import numpy as np
from assembly_lab.studies import table
from assembly_lab.protocols import STORE
from .v70_sixd import simulate, verify, cases
from .v70_sixd_audit import BASE


if __name__=="__main__":
    names = (BASE/"history/folders.txt").read_text().splitlines()
    selected = [(STORE/name,dict(case,gate="1 ms")) for case,name in zip(cases(),names)]
    rows = []
    with ProcessPoolExecutor(4) as workers:
        for (old,_),new in zip(selected,workers.map(simulate,[c for _,c in selected])):
            for i,(before,after) in enumerate(zip(verify(old),verify(new)),1):
                key = f"trial_{i:03d}.npz"
                with np.load(old/key) as a,np.load(new/key) as b:
                    # Up to the initial release decision all states must match.
                    end = (before["release_index"] or len(a["raw"])-1)+1
                    np.testing.assert_array_equal(a["raw"][:end],b["raw"][:end])
                    r = after["release_index"]
                    if r and not np.all(b["gate_min_N"][r-300:r+1:20]>.1):
                        raise ValueError("early release")
                rows.append(dict(original=old.name,previous=before["reason"],**after))
    if len(rows)!=232:
        raise ValueError("missing branches")
    table(BASE/"gate_all.csv",rows)
