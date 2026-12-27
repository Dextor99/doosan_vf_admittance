"""A4 success counts and serial decision latency without pooling abstentions."""
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.colors import LinearSegmentedColormap
import numpy as np

from .a4_evidence import group
from .a4_protocol import ENDPOINTS, METHODS
from .analyze_a4 import COHORTS


def plot(rows, folder):
    cells = group(rows, "cohort", "method")
    labels = ("D13  calibrated", "D13  XJC", "G2  light", "G2  preload", "G4  light", "G4  preload")
    columns = [(m, "strict_") for m in METHODS]+[(m, "") for m in METHODS[4:]]
    names = ["M1", "M2", "M3", "M4", "F1", "F2", "F1+", "F2+"]
    fig = plt.figure(figsize=(15, 10))
    fig.subplots_adjust(left=.108, right=.972, top=.847, bottom=.13, hspace=.51, wspace=.19)
    fig.text(.037, .95, "S1-A4    |    Robust gates and simulated fallback", weight="bold", fontsize=18)
    fig.text(.037, .912, "Success counts   /   D13: 48 each, old frame only    /    G2 and G4: 64 each    /    F1+ and F2+ include actions after abstention", fontsize=11)
    grid = fig.add_gridspec(2, 3, height_ratios=[1., 1.06])
    cmap = LinearSegmentedColormap.from_list("sea", ["#eff2f6", "#91d2c5", "#066963"])
    for j, (k, title) in enumerate(zip(ENDPOINTS, ("Physically seated", "No side load", "Fixture strict"))):
        ax = fig.add_subplot(grid[0, j])
        counts = np.array([[sum(r[pre+k] for r in cells[c, m]) for m, pre in columns] for c in COHORTS])
        rates = counts/np.array([48, 48, 64, 64, 64, 64])[:, None]
        ax.imshow(rates, vmin=0, vmax=1, cmap=cmap, aspect="auto")
        ax.set_title(title, weight="bold", fontsize=13, pad=12)
        ax.set_xticks(range(8), names)
        ax.set_yticks(range(6), labels if j == 0 else [])
        for (y, x), n in np.ndenumerate(counts):
            ax.text(x, y, n, color="white" if rates[y, x] > .7 else "#153049",
                    ha="center", va="center", fontsize=11)
        for y in (1.5, 3.5):
            ax.axhline(y, color="white", linewidth=3)
        ax.axvline(5.5, color="#dd7831", lw=2)
        for edge in ax.spines.values():
            edge.set_visible(False)
        ax.tick_params(length=0, pad=6)
    ax = fig.add_subplot(grid[1, :2])
    for j, m in enumerate(METHODS[4:]):
        color = ["#145b75", "#e07e38"][j]
        bp = ax.boxplot([[r["ms"] for r in cells[c, m]] for c in COHORTS],
                        positions=np.arange(6)+.33*(j-.5), widths=.28, patch_artist=True,
                        medianprops=dict(color="white", lw=1.6),
                        flierprops=dict(marker=".", markersize=3, markeredgecolor=color),
                        boxprops=dict(facecolor=color, edgecolor=color),
                        whiskerprops=dict(color=color), capprops=dict(color=color))
        bp["boxes"][0].set_label(["F1 rigid", "F2 compliant"][j])
    ax.set_xticks(range(6), [v.replace("  ", "\n") for v in labels])
    ax.set_title("End-to-end decisions   /   serial replay", weight="bold", loc="left", pad=12)
    ax.set_ylabel("Latency (ms)")
    ax.legend(ncol=2, loc="upper right", frameon=False)
    ax.set_ylim(bottom=0, top=ax.get_ylim()[1]*1.18)
    bx = fig.add_subplot(grid[1, 2])
    bx.set_title("Pose coverage vs. compression", weight="bold", pad=12)
    colors = ["#145b75", "#e07e38"]
    for i, c in enumerate(COHORTS):
        s = cells[c, METHODS[4]]
        valid = [r["area_ratio"] for r in s if r["gate_reason"] != "empty_joint"]
        bx.scatter(100*np.mean(valid), 100*np.mean([r["joint_contains_truth"] for r in s]),
                   s=60, color=colors[i % 2], marker=["o", "s", "^"][i//2])
        dx, dy = [(-4, -14), (-5, -25), (-6, 6), (5, -2), (-6, -11), (5, -2)][i]
        bx.annotate(labels[i].replace("  ", " "), (100*np.mean(valid),
                    100*np.mean([r["joint_contains_truth"] for r in s])), xytext=(dx, dy),
                    textcoords="offset points", ha="right" if dx < 0 else "left", fontsize=9)
    bx.set(xlim=(70, 103), ylim=(50, 109), xlabel="Nonempty joint / visual hull area (%)",
           ylabel="Initial poses retained (%)")
    for p in (ax, bx):
        p.spines[["right", "top"]].set_visible(False)
        p.set_axisbelow(True)
        p.grid(axis="y", color="#dde5ea")
    fig.text(.5, .038, "M1 vision    /    M2 wrench + visual yaw    /    M3 fixed blend    /    M4 adaptive blend    /    F1 and F2 count abstentions as failures.",
             ha="center", fontsize=11)
    folder.mkdir(parents=True, exist_ok=True)
    fig.savefig(folder/"fusion_comparison.png", dpi=122)
    plt.close(fig)
