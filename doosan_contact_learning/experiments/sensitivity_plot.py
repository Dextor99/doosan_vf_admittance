"""Compare discretizations at the tightest collision tolerance."""
import os
import numpy as np
from .records import ROOT


def draw(rows, output):
    os.environ.setdefault("MPLCONFIGDIR", str(ROOT/".tmp"/"matplotlib"))
    from matplotlib.figure import Figure
    tol = min(r["ccd_tolerance"] for r in rows)
    tight = [r for r in rows if r["ccd_tolerance"] == tol]
    dt = sorted({r["dt_s"] for r in tight}, reverse=True)
    segments = sorted({r["segments"] for r in tight})
    fig = Figure(figsize=(12, 7.6))
    grid = fig.subplots(2, 2, sharex=True)
    fig.subplots_adjust(left=.09, right=.96, top=.79, bottom=.12, hspace=.32, wspace=.21)
    fig.text(.06,.93,"T13    |    Chamfer sensitivity",color="#15344d",fontsize=20,weight="bold")
    fig.text(.96,.935,f"Mean of four offsets   /   CCD {tol:g}",ha="right",color="#007e78")
    for ax, (key, scale, label) in zip(grid.flat, [
            ("peak_n",1,"Peak force norm (N)"), ("axial_impulse_ns",1000,"Axial impulse (mN s)"),
            ("max_penetration_m",1e6,"Max penetration (µm)"), ("final_depth_m",1000,"Final depth (mm)")]):
        for j, n in enumerate(segments):
            for phase in ("face","seam"):
                subset = [r for r in tight if r["segments"]==n and r["orientation"]==phase]
                y = [np.mean([r[key]*scale for r in subset if r["dt_s"]==t]) for t in dt]
                ax.plot(range(len(dt)), y, "o-" if phase=="face" else "s--", label=f"{n} / {phase}",
                        color=["#027c77","#d95b23","#4862b3"][j%3], lw=1.8, ms=5)
        ax.set_title(label, loc="left", color="#15344d")
        ax.spines[:].set_visible(False)
        ax.grid(color="#dce7ec")
        ax.ticklabel_format(axis="y",useOffset=False)
        ax.set_xticks(range(len(dt)),[f"{t*1000:g}" for t in dt])
    for ax in grid[1]:
        ax.set_xlabel("Integration step (ms)")
    fig.legend(*grid[0,0].get_legend_handles_labels(), ncol=4, loc="upper center",
               bbox_to_anchor=(.5,.914), frameon=False)
    fig.savefig(output,dpi=145)
