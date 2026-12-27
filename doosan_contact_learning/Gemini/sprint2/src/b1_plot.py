"""Regenerate B1.1 diagnostic and archived holdout panels from public evidence."""
import csv
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from b1_xjc import OUT, AXES, FS
from b1_history import audit


def draw():
    with (OUT/"b1_linearity.csv").open() as f:
        channels = [r for r in csv.DictReader(f) if r["phase"] == "empty"]
    raw = np.array([float(r["raw_mean"]) for r in channels])
    archive, _, y, err, train = audit(OUT/"historical_20_poses.csv")
    ink, teal, gray = "#162e47", "#006e6d", "#60778b"
    fig = plt.figure(figsize=(13.8,7.4))
    ax, bx, cx = fig.subplots(1, 3, gridspec_kw={"width_ratios":[1.3,1,1]})
    fig.subplots_adjust(top=.72, bottom=.22, left=.065, right=.965, wspace=.42)
    fig.text(.045, .915, "XJC   /   Static readings and historical fit", size=21, weight="bold", color=ink)
    fig.text(.045, .862, "Stationary tool assembly. No added mass. The archived orientation study does not validate the current installation.",
             size=12, color=gray)
    ax.set_title("A    Current raw mean", loc="left", weight="bold", color=ink)
    ax.set_xlabel("Signed fraction of full scale (%)", color=ink)
    ax.set(xlim=(-108,58), yticks=range(6), yticklabels=AXES, ylim=(5.55,-.55))
    ax.axvspan(-5, 5, color="#eff2f7")
    ax.axvline(0., lw=1, color=gray)
    for j, percent in enumerate(100*raw/FS):
        color = "#b74226" if abs(percent) > 50 else teal
        ax.barh(j, percent, height=.55, color=color)
        ax.text(percent+(-2 if percent<0 else 2), j, f"{percent:.1f}", va="center",
                ha="right" if percent < 0 else "left", color=ink)
    for axis, offset, name, unit in [(bx,0,"B    Archive force","N"),(cx,3,"C    Archive moment","N m")]:
        axis.set_title(name, loc="left", weight="bold", color=ink)
        for i, (values, label, color) in enumerate(((y,"Before",gray), (err,"After",teal))):
            z = np.sqrt((values[~train, offset:offset+3]**2).mean(0))
            axis.bar(np.arange(3)+.17*(2*i-1), z, width=.32, color=color, label=label)
        axis.set(yscale="log", xticks=range(3), xticklabels=AXES[offset:offset+3])
        axis.set_ylabel("Holdout RMS ("+unit+", log scale)", color=ink)
        axis.grid(axis="y", alpha=.23)
    for axis in (ax,bx,cx):
        axis.set_axisbelow(True)
        axis.spines[["right","top"]].set_visible(False)
        axis.tick_params(colors=ink)
    cx.legend(frameon=False, ncol=2, loc="upper right", bbox_to_anchor=(1.,1.21))
    fig.text(.05,.105, f"A     {channels[0]['n']} frames over {float(channels[0]['seconds']):.2f} s. Gray band shows ±5% FS for reference. Tool weight is included.", color=gray, size=11)
    fig.text(.05,.056, "B–C     Historical run only (15 train / 5 held out). No current gravity model, load step or servo-noise bound is inferred.", color=gray, size=11)
    (OUT/"figures").mkdir(exist_ok=True)
    fig.savefig(OUT/"figures/b1_ft_calibration.png", dpi=165)
    plt.close(fig)


if __name__ == "__main__":
    draw()
