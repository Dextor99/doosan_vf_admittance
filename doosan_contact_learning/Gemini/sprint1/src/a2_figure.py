"""Main cohort success rates and empirical paired outcomes."""
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Patch
import numpy as np

from .a2_control import METHODS
from .a2_geometry import FIXTURES
from .run_a2 import ENDPOINTS, PRIMARY


def plot(data, directory):
    cells = {c["key"]: c for c in data["cells"] if c["arm"] == PRIMARY}
    ordered = [cells[f.key] for f in FIXTURES]
    labels = [f"{f.name[:2]}     {f.inner or '–'} / {f.outer or '–'}" for f in FIXTURES]
    colors = {"both": "#156878", "vision_only": "#71c6b8", "wrench_only": "#8494cd",
              "hybrid_only": "#ec923e", "none": "#e2e7ef"}
    fig, axes = plt.subplots(2, 3, figsize=(13, 9.4), gridspec_kw={"height_ratios": [1.25, 1]})
    fig.subplots_adjust(left=.134, right=.975, top=.858, bottom=.122, wspace=.13, hspace=.29)
    fig.text(.035, .95, "S1-A2    |    Constraint isolation and transfer", size=18, weight="bold")
    fig.text(.035, .914, "32 paired starts per row    /    3 ms contact    /    regular descent    /    XY deadband 0.25 N    /    M4 is offline", size=11)
    y = np.arange(len(ordered))
    for j, (endpoint, title) in enumerate(zip(ENDPOINTS, ("Physically seated", "No side load", "Fixture strict"))):
        a, b = axes[:, j]
        values = np.array([[100*c["methods"][m][endpoint]/c["methods"][m]["n"]
                            for m in METHODS] for c in ordered])
        a.set_title(title, pad=10, size=13, weight="bold")
        a.imshow(values, vmin=0, vmax=100, cmap="Blues", aspect="auto")
        a.set_xticks(range(4), ["M1", "M2", "M3", "M4*"])
        for (i, k), v in np.ndenumerate(values):
            a.text(k, i, f"{v:.1f}%", ha="center", va="center", size=10,
                   color="white" if v > 58 else "#142940")
        left = np.zeros(len(y))
        for key, color in colors.items():
            counts = np.array([c["outcomes"][endpoint][key] for c in ordered])
            b.barh(y, counts, left=left, height=.78, color=color)
            for i, n in enumerate(counts):
                if n:
                    b.text(left[i]+n/2, i, str(n), ha="center", va="center", fontsize=8,
                           color="white" if key == "both" else "#142940")
            left += counts
        b.set(xlim=(0, 32), xticks=[0, 8, 16, 24, 32], ylim=(len(y)-.5, -.5))
        for ax in (a, b):
            ax.set_yticks(y, labels if j == 0 else [])
            ax.tick_params(length=0, pad=6)
            for line in (2.5, 5.5, 7.5):
                ax.axhline(line, color="#a4b3c4", lw=.85)
            for spine in ax.spines.values():
                spine.set_visible(False)
    for ax in axes[:, 0]:
        ax.text(-.04, 1.035, "In / out (mm)", transform=ax.transAxes, ha="right", size=10)
    axes[1, 0].set_title("Paired outcomes (counts)", loc="left", pad=10, weight="bold")
    names = ["M1 & M2", "M1, no M2", "M2, no M1", "M3 alone", "All fail"]
    fig.legend([Patch(color=c) for c in colors.values()], names, loc="lower center",
               bbox_to_anchor=(.5, .044), ncol=5, frameon=False, fontsize=11)
    fig.text(.5, .022, "M1 vision    /    M2 wrench    /    M3 wrench + visual yaw    /    * best recorded branch.    Empirical outcomes, not feasibility guarantees.",
             ha="center", size=10)
    directory.mkdir(parents=True, exist_ok=True)
    fig.savefig(directory/"decoupling_complementarity.png", dpi=130)
    plt.close(fig)
