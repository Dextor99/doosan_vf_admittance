"""Plot the two continuous references verified by T17."""
import os
import numpy as np
from .records import ROOT


def draw(folder, a, b, start):
    os.environ.setdefault("MPLCONFIGDIR", str(ROOT/".tmp"/"matplotlib"))
    from matplotlib.figure import Figure

    fig = Figure(figsize=(12, 6.4))
    axes = fig.subplots(2, 2)
    fig.subplots_adjust(left=.082, right=.975, top=.81, bottom=.105, hspace=.48, wspace=.23)
    fig.text(.045,.925,"T17    |    Same contact, two commands",color="#19394c",fontsize=18,weight="bold")
    fig.text(.045,.868,"Time from first command   /   shaded interval = five control periods",
             color="#536f84",fontsize=11)
    t = np.array([r["time_s"]-start for r in a])*1000
    for rows, label, color in [(a,"A   Advance","#c45925"), (b,"B   Advance + correct X","#007e78")]:
        def col(key):
            return np.array([r[key] for r in rows])*1000
        force = np.hypot(col("constraint_x_n"),col("constraint_y_n"))
        for ax, values in zip(axes.flat, (col("cmd_x_m"),col("x_m"),force,col("depth_m"))):
            ax.plot(t,values,label=label,color=color,lw=1.7,
                    drawstyle="steps-post" if ax is axes[0,0] else "default")
    titles = ["Command X (mm)", "Peg centre X (mm)", "Lateral force (mN)", "Tip depth (mm)"]
    for ax, title in zip(axes.flat,titles):
        ax.set_title(title,loc="left",color="#15344d")
        ax.axvspan(0,100,color="#e8f3f4",zorder=-2)
        ax.set_xlim(t[0],t[-1] if ax is axes[1,1] else 300)
        ax.spines[:].set_visible(False)
        ax.grid(color="#dde8ed")
        ax.set_xlabel("Time (ms)")
    fig.legend(*axes[0,0].get_legend_handles_labels(),loc="upper right",frameon=False,
               bbox_to_anchor=(.98,.965),ncol=2)
    fig.savefig(folder/"figures"/"branches.png",dpi=140)
