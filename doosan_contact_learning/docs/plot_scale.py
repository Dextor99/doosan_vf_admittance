"""Rebuild the T23a baseline diagnostic from the archived five-horizon comparisons."""
import csv
import os
from pathlib import Path

import numpy as np

DOCS = Path(__file__).resolve().parent
os.environ.setdefault("MPLCONFIGDIR", str(DOCS.parent/".tmp"/"matplotlib"))
from matplotlib.figure import Figure

SOURCE = DOCS.parent/"outputs/scale_check/20261222T021712_159426Z_eac77fc99759/windows.csv"


def plot(path):
    with path.open(encoding="utf-8") as f:
        rows = list(csv.DictReader(f))
    fig = Figure(figsize=(11, 6), layout="constrained")
    axes = fig.subplots(2, 2, sharex=True, sharey=True)
    ms = [20,40,60,80,100]
    for col, stage in enumerate(("mouth","inside")):
        for row, key in enumerate(("end","mean")):
            ax = axes[row, col]
            ax.set_title(("Mouth" if col==0 else "Inside") + ("   /   point sample" if row==0 else "   /   20 ms average"))
            ax.set_xticks(ms)
            ax.set_ylim(0,16)
            ax.grid(axis="y", alpha=.25)
            if not col:
                ax.set_ylabel("RMS (mN)")
            if row:
                ax.set_xlabel("Horizon (ms)")
            for term, dt, color, label in [("effect",250,"#17645c","Action effect at 0.125 ms"),
                                            ("diff",500,"#c14822","Step change 0.5 → 0.25 ms"),
                                            ("diff",250,"#415fa5","Step change 0.25 → 0.125 ms")]:
                values = []
                for t in ms:
                    part = [float(r[key+"_"+term+"_n"]) for r in rows if r["stage"]==stage
                            and int(r["ms"])==t and int(r["coarse_us"])==dt]
                    if len(part)!=24:
                        raise ValueError("expected 24 paired actions")
                    values.append(1000*np.sqrt(np.mean(np.square(part))))
                ax.plot(ms,values,"o-",color=color,label=label,lw=2,ms=4)
    fig.suptitle("Paired force response to a 0.1 mm command   /   four parents per stage",fontsize=14)
    fig.legend(*axes[0,0].get_legend_handles_labels(),ncols=3,loc="outside lower center",frameon=False)
    fig.savefig(DOCS/"assets"/"t23a_grid.png",dpi=150)


if __name__=="__main__":
    plot(SOURCE)
