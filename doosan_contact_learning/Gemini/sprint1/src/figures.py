"""Compact figures from the balanced 3 ms matrix only."""
import matplotlib
matplotlib.use("Agg")
from matplotlib import pyplot as plt
from matplotlib.lines import Line2D
import numpy as np

from .run_a1 import GAPS, MODES, YAWS

COLORS = ("#263c57", "#127b91", "#d46c14", "#914eaa")
MARKERS = ("o", "s", "^", "D")
LABELS = ("4 N/mm", "1 N/mm", "0.3 N/mm", "XY admittance")


def series(ax, x, y, i, categorical):
    # Horizontal offsets distinguish coincident markers without moving rates.
    shift = (i-1.5)*.036 if categorical else 0.
    ax.plot(np.asarray(x)+shift, y, color=COLORS[i], linewidth=1.3,
            marker=MARKERS[i], markersize=3, alpha=.97, clip_on=False)


def style(ax):
    ax.set_axisbelow(True)
    ax.grid(axis="y", color="#dae2ea", linewidth=.65)
    ax.tick_params(length=0, pad=4, labelsize=8)
    for spine in ax.spines.values():
        spine.set_visible(False)


def header(fig, title, note):
    fig.text(.059, .976, title, fontsize=17, color="#132943", weight="bold", va="top")
    fig.text(.06, .939, note, color="#41546c", fontsize=10, va="top")
    lines = [Line2D([], [], color=c, marker=m, lw=2, markersize=5)
             for c, m in zip(COLORS, MARKERS)]
    fig.legend(lines, LABELS, frameon=False, ncol=4, loc="upper right",
               bbox_to_anchor=(.97, .982), fontsize=10)


def capture(rows, folder):
    fig = plt.figure(figsize=(14.8, 13.2))
    header(fig, "Translation  /  D profile + post",
           "3 ms contacts   •   Two directions per point (0°, 45°)   •   "
           "Rate markers are offset horizontally by mode   •   Force is the mean of two peaks")
    panels = fig.add_gridspec(3, 3, left=.075, right=.975, top=.875, bottom=.063,
                              wspace=.16, hspace=.28)
    for i, w in enumerate((0, 1, 2)):
        for j, mu in enumerate((.05, .18, .30)):
            block = [r for r in rows if r["rim_mm"] == w and r["mu"] == mu]
            axes = panels[i, j].subgridspec(3, 1, hspace=.14).subplots(sharex=True)
            axes[0].set_title(f"Chamfers {w} mm     /     μ = {mu:.2f}", loc="left",
                              fontsize=11, weight="bold", color="#193650", pad=9)
            for a, field, label in zip(axes, ("strict_ok", "physically_seated", "peak_force_N"),
                                       ("Strict", "Seated", "Peak (N)")):
                style(a)
                a.axvspan(-2.6, 0, color="#f3f6fa", zorder=-1)
                a.set_xlim(-2.6, 1.1)
                a.set_xticks(sorted(GAPS))
                if j == 0:
                    a.set_ylabel(label, fontsize=9, labelpad=5)
                rate = field != "peak_force_N"
                if rate:
                    a.set_ylim(-.12, 1.12)
                    a.set_yticks([0, .5, 1], ["0", "½", "1"])
                else:
                    a.axhline(12, color="#ae5060", ls="--", lw=.85)
                    a.set_ylim(0, max(14, 1.05*max(r[field] for r in rows)))
                    a.set_yticks([0, 6, 12])
                for index, mode in enumerate(MODES):
                    means = [np.mean([r[field] for r in block
                                      if r["target_gap_mm"] == g and r["mode"] == mode])
                             for g in sorted(GAPS)]
                    series(a, sorted(GAPS), means, index, rate)
    fig.supxlabel("Target gap (mm)    /    shaded region: negative planar margin", fontsize=11, y=.018)
    fig.savefig(folder/"capture_vs_gap.png", dpi=145)
    plt.close(fig)


def yaw_plot(rows, limits, folder):
    fig, axes = plt.subplots(2, 2, figsize=(14, 8.7))
    fig.subplots_adjust(left=.075, right=.965, top=.81, bottom=.12, wspace=.2, hspace=.37)
    header(fig, "Yaw  /  centered commands",
           "3 ms contacts   •   Nine settings per mode and yaw (3 chamfers × 3 friction values)   "
           "•   Each rate includes stops   •   Overlapping points are slightly offset")
    for ax, label, key in zip(axes.flat,
                              ("Strict pass", "Physically seated", "Peak force (N)", "Yaw at release or stop (°)"),
                              ("strict_ok", "physically_seated", "peak_force_N", "pre_yaw_deg")):
        style(ax)
        ax.set_title(label, loc="left", fontsize=12, weight="bold", color="#193650", pad=9)
        ax.set_xticks(YAWS)
        ax.set_xlim(2.82, 7.18)
        ax.axvspan(limits["center"], limits["outer_free_translation"], color="#fff3d9", zorder=-1)
        ax.axvspan(limits["outer_free_translation"], 7.18, color="#f9e6e5", zorder=-1)
        for bound in limits.values():
            ax.axvline(bound, lw=.7, color="#987366", ls="--")
        rate = key in ("strict_ok", "physically_seated")
        if rate:
            ax.set_ylim(-.08, 1.08)
            ax.set_yticks([0, 1/3, 2/3, 1], ["0/9", "3/9", "6/9", "9/9"])
        if key == "peak_force_N":
            ax.axhline(12, color="#ae5060", ls="--", lw=1)
        if key == "pre_yaw_deg":
            ax.plot(YAWS, YAWS, "--", color="#657384", lw=1)
        for i, m in enumerate(MODES):
            values = [[r[key] for r in rows if r["mode"] == m and r["yaw_deg"] == y] for y in YAWS]
            x = np.array(YAWS) + (i-1.5)*.038
            if not rate:
                ax.vlines(x, np.min(values, axis=1), np.max(values, axis=1),
                          color=COLORS[i], lw=1.4, alpha=.5)
            series(ax, x, np.mean(values, axis=1), i, False)
        if not rate:
            ax.set_xlabel("Commanded yaw (°)", labelpad=6)
    fig.text(.075, .021, "Amber: centered limit exceeded (4.107°)     /     "
             "Red: no straight-wall translation fits (above 5.201°)     /     "
             "Lower panels: mean and full range", fontsize=10, color="#41546c")
    fig.savefig(folder/"yaw_vs_compliance.png", dpi=145)
    plt.close(fig)


def plot(rows, limits, folder):
    folder.mkdir(parents=True, exist_ok=True)
    main = [r for r in rows if r["contact_ms"] == 3 and r["rim_mm"] == r["post_mm"]
            and r["mode"] in MODES]
    capture([r for r in main if r["group"] == "translation"], folder)
    yaw_plot([r for r in main if r["group"] == "yaw"], limits, folder)
