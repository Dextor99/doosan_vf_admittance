"""Camera-ready six-metric benchmark. Every cell uses the same paired denominator."""
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle

from .s1_final_policy import METHODS, PG
from .s1_final_run import OUT

INK, MUTED, TEAL, BLUE = "#122942", "#485e72", "#006d63", "#7995ae"
LABELS = ("Vision", "Clipped vision", "Single touch M4", "Fixed probes", "PG-3T")
HEAD = ("Seated ↑", "No side load ↑", "Strict margin ↑", "Overloads ↓", "Cycle time ↓", "Probes ↓")
SCOPES = (("ALL", "All conditions"), ("A", "A6 archive"), ("B1", "Unseen pentagon G5"),
          ("B2", "Unseen clearance / G2 + G4"))


def draw(data):
    cells = data["cells"]
    fig = plt.figure(figsize=(15.8, 11.1), facecolor="white")
    fig.text(.033, .95, "PG-3T   /   Paired assembly outcomes and cost", size=22, weight="bold", color=INK)
    fig.text(.033, .917, "448 matched conditions     •     256 archived + 192 held out     •     "
             "Same initial state, observation and noise stream within each comparison", size=12, color=MUTED)
    x0, gap = .168, .135
    for j, title in enumerate(HEAD):
        fig.text(x0+gap*j, .861, title, size=12.4, weight="bold", color=INK)
        fig.text(x0+gap*j, .84, ("percent", "percent", "percent", "percent", "median seconds", "mean count")[j],
                 size=10, color=MUTED)
    for i, (scope, title) in enumerate(SCOPES):
        cell = cells[scope]
        n = cell[PG]["n"]
        top = .798-.182*i
        fig.add_artist(Rectangle((.029, top-.004), .94, .025, transform=fig.transFigure,
                                 facecolor="#eaf1f6", edgecolor="none"))
        fig.text(.035, top+.002, f"{scope}    {title}    /    n = {n}", size=11.5,
                 weight="bold", color=INK)
        levels = "    /    ".join(str(k) for k in cell[PG]["tiers"])
        fig.text(.96, top+.002, f"PG-3T    ·    Tier 1 / 2 / 3     {levels}",
                 color=TEAL, ha="right", size=10.5, weight="bold")
        for row, (m, label) in enumerate(zip(METHODS, LABELS)):
            y = top-.024-row*.028
            color = TEAL if m == PG else INK
            weight = "bold" if m == PG else "normal"
            fig.text(.036, y, label, va="center", size=11, weight=weight, color=color)
            d = cell[m]
            numbers = [*(100*k/n for k in d["counts"]), d["seconds"]["p50"], d["probes_mean"]]
            for j, (v, scale) in enumerate(zip(numbers, (100., 100., 100., 100., 16., 4.))):
                x = x0+gap*j
                width = .079
                for length, fill in ((1., "#e9eef3"), (v/scale, TEAL if m == PG else BLUE)):
                    fig.add_artist(Rectangle((x, y-.005), length*width, .010,
                                             transform=fig.transFigure, facecolor=fill, edgecolor="none"))
                fig.text(x+.121, y, f"{v:.1f}" if j < 4 else f"{v:.2f}", ha="right", va="center",
                         color=color, weight=weight, size=10.6)
    front = data["pareto_common"]["ALL"]
    note = ("No fixed baseline dominates PG-3T across the six pooled metrics."
            if PG in front else "A fixed baseline dominates PG-3T on the pooled comparison.")
    fig.text(.033, .057, note, color=TEAL, size=12, weight="bold")
    fig.text(.033, .031, "Arrows mark the preferred direction. Tracks span 100%, 16 s or 4 probes. "
             "Time includes early stops. Only methods evaluated on all cohorts are shown.", size=10.2, color=MUTED)
    target = OUT/"figures/pg3t_heldout_benchmark.png"
    target.parent.mkdir(exist_ok=True)
    fig.savefig(target, dpi=240, metadata={"Title":"PG-3T held-out benchmark"})
    plt.close(fig)
