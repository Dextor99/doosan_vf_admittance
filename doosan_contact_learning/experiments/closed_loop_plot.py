"""T15 load and progress comparisons."""
import csv
import os
import numpy as np
from .records import ROOT


def draw(folder, pairs):
    os.environ.setdefault("MPLCONFIGDIR", str(ROOT/".tmp"/"matplotlib"))
    from matplotlib.figure import Figure

    fig = Figure(figsize=(12, 7))
    axes = fig.subplots(2, 2)
    fig.subplots_adjust(left=.085, right=.97, top=.80, bottom=.105, hspace=.46, wspace=.25)
    fig.text(.055,.93,"T15    |    Lateral admittance",color="#19394c",fontsize=19,weight="bold")
    p = pairs[0]
    caption = f"+X   /   {p['segments']} segments   /   {p['orientation']}   /   {p['dt_s']*1000:g} ms"
    fig.text(.055,.875,caption,color="#536f84",fontsize=11)
    for mode, color in [("off","#d5692d"),("on","#007e78")]:
        with (folder/f"trace_{mode}.csv").open() as f:
            rows = list(csv.DictReader(f))
        def col(key):
            return np.array([float(r[key]) for r in rows])
        t = col("time_s")
        force = np.hypot(col("constraint_x_n"),col("constraint_y_n"))
        impulse = np.r_[0., np.cumsum(force[:-1]*np.diff(t))]
        series = [(force*1000,"Lateral force (mN)"), (impulse*1000,"Cumulative lateral impulse (mN s)"),
                  (col("x_m")*1000,"Peg centre X (mm)"), (col("depth_m")*1000,"Tip depth (mm)")]
        for ax,(values,title) in zip(axes.flat,series):
            ax.plot(t,values,color=color,label="Admittance "+mode,lw=1.5)
            ax.set_title(title,loc="left",color="#15344d")
            ax.set_xlim(max(0,p["first_s"]-.08), t[-1])
            ax.spines[:].set_visible(False)
            ax.grid(color="#dde8ed")
            ax.set_xlabel("Time (s)")
    fig.legend(*axes[0,0].get_legend_handles_labels(), loc="upper right",frameon=False,
               bbox_to_anchor=(.97,.96),ncol=2)
    fig.savefig(folder/"figures"/"comparison.png",dpi=145)
