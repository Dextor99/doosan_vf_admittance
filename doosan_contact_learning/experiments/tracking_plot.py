"""Offline tracking plot, with a second column showing individual commands."""
import os

import numpy as np

from .records import ROOT


def plot_tracking(rows, cfg, output):
    os.environ.setdefault("MPLCONFIGDIR", str(ROOT / ".tmp" / "matplotlib"))
    from matplotlib import font_manager, rc_context
    from matplotlib.figure import Figure
    from matplotlib.ticker import MaxNLocator

    def mm(key):
        return 1000 * np.array([r[key] for r in rows])

    t = np.array([r["time_s"] for r in rows])
    move = cfg["move_duration_s"]
    period = cfg["control_dt_s"]
    middle = move / 2
    radius = min(3 * period, middle)
    zoom = (t >= middle - radius - 1e-12) & (t <= middle + radius + 1e-12)
    navy, teal, orange, muted = "#18344D", "#007C78", "#CF6224", "#577083"
    cjk = next((f.name for f in font_manager.fontManager.ttflist
                if f.name.startswith("Noto Sans CJK")), None)

    def label(zh, en):
        return zh if cjk else en

    with rc_context({"font.family": cjk or "DejaVu Sans", "font.size": 10,
                     "axes.unicode_minus": False, "text.color": navy,
                     "xtick.color": muted, "ytick.color": muted, "axes.labelcolor": navy}):
        fig = Figure(figsize=(12, 8), facecolor="white")
        grid = fig.subplots(3, 2, sharex="col", width_ratios=[2.2, 1])
        fig.subplots_adjust(left=.095, right=.972, top=.79, bottom=.095, wspace=.22, hspace=.27)
        fig.text(.055, .937, label("空场位置跟随", "Free-space tracking"),
                 fontsize=21, weight="bold")
        fig.text(.97, .941, "T06    /    MUJOCO", color=teal, ha="right", weight="bold")
        series = (
            ("ref_z_m", "z_m", label("销中心高度  (mm)", "Centre Z  (mm)")),
            ("ref_vz_m_s", "vz_m_s", label("Z 轴速度  (mm/s)", "Z velocity  (mm/s)")),
            ("path_error_m", "error_m", label("跟踪误差  (mm)", "3D error  (mm)")),
        )
        for col, mask in enumerate((slice(None), zoom)):
            for i, (ideal, observed, title) in enumerate(series):
                ax = grid[i, col]
                ax.spines[:].set_visible(False)
                ax.set_axisbelow(True)
                ax.grid(axis="y", color="#E0EAEE")
                ax.tick_params(length=0, pad=5)
                ax.yaxis.set_major_locator(MaxNLocator(5))
                if not col:
                    ax.set_ylabel(title, labelpad=9)
                    ax.axvspan(move, t[-1], color="#E3F4F1")
                    ax.axvline(move, color=teal, lw=.8, linestyle=":")
                if i == 0:
                    ax.step(t[mask], mm("cmd_z_m")[mask], where="post", lw=1.1,
                            color=orange, label=label("下发指令", "Held command"))
                ax.plot(t[mask], mm(ideal)[mask], lw=1.6, color=navy, linestyle="--",
                        label=label("连续参考", "Ideal path"), zorder=3)
                ax.plot(t[mask], mm(observed)[mask], lw=1.7 if i != 2 else 1.0, color=teal,
                        label=label("实际位置 / 速度", "Measured position / velocity"))
                ax.set_xlim(t[mask][0], t[mask][-1])
            grid[2, col].set_xlabel(label("仿真时间  (s)", "Simulation time  (s)"))
        grid[0, 0].set_title(label("全程  ·  浅绿色为保持阶段", "Full run  /  shaded hold"),
                             loc="left", fontsize=11, pad=12)
        grid[0, 1].set_title(label("运动中段放大", "Mid-move detail"), loc="left", fontsize=11, pad=12)
        fig.legend(*grid[0, 0].get_legend_handles_labels(), loc="upper left",
                   bbox_to_anchor=(.045, .914), ncol=3, frameon=False)
        fig.text(.97, .879, label("误差图    虚线为参考与实际之差，实线为指令与实际之差",
                                  "Error norms   /   dashed: path   ·   solid: command"),
                 ha="right", color=muted, fontsize=9)
        fig.savefig(output, dpi=160)
