"""Decision-time measurements, with gaps wherever a channel is unavailable."""
import os
import numpy as np
from .records import ROOT


def draw(folder, samples):
    os.environ.setdefault("MPLCONFIGDIR", str(ROOT/".tmp"/"matplotlib"))
    from matplotlib.figure import Figure

    fig = Figure(figsize=(12, 6))
    axes = fig.subplots(2, 2)
    fig.subplots_adjust(left=.085, right=.97, top=.80, bottom=.11, hspace=.52, wspace=.24)
    fig.text(.055,.92,"T18    |    Observations at decision time",color="#19394c",fontsize=19,weight="bold")
    fig.text(.055,.858,"Task frame   /   Latest delivered measurements   /   Gaps indicate unavailable data",
             color="#536f84",fontsize=11)
    t = [s["time_s"] for s in samples]
    def values(name, key, index):
        return [1000*s[name]["frames"][-1]["value"][key][index] if s[name]["frames"] else np.nan
                for s in samples]
    colors = ["#007e78", "#c45925", "#4264a3"]
    axes[0,0].plot(t, values("vision","tip_m",0), ".-", color=colors[0], ms=4)
    axes[0,1].plot(t, values("wrist","wrench",0), color=colors[1])
    axes[1,0].plot(t, values("pose","error_m",2), color=colors[2])
    for name, color in zip(("vision","wrist","pose"), colors):
        ages = [1000*s[name]["age_s"] if s[name]["frames"] else np.nan for s in samples]
        axes[1,1].plot(t, ages, label=name, color=color, lw=1.3, linestyle="--" if name == "pose" else "-")
    axes[1,1].legend(frameon=False, ncol=3, loc="upper right", fontsize=9)
    axes[1,1].set_ylim(-4, max(70, axes[1,1].get_ylim()[1]*1.4))
    for ax,title in zip(axes.flat,("Visual tip X (mm)", "Wrist Fx (mN)",
                                   "Centre Z minus reference Z (mm)", "Sample age (ms)")):
        ax.set_title(title, loc="left", color="#15344d")
        ax.set_xlim(0,t[-1])
        ax.spines[:].set_visible(False)
        ax.grid(color="#dde8ed")
        ax.set_xlabel("Decision time (s)")
    fig.savefig(folder/"figures"/"observations.png",dpi=140)
