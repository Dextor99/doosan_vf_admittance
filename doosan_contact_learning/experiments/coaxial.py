"""Paired free-space and coaxial straight-bore integration for T08."""
import math
import os

import numpy as np

from contact_sim.fixture import StraightBore
from .records import ROOT

BORE_CONFIG = ROOT / "configs" / "approach_bore.json"


def validate_coaxial(cfg):
    for key in ("initial_center_world_m", "target_center_world_m"):
        if any(cfg[key][:2]):
            raise ValueError("T08 requires coaxial motion")
    spec = StraightBore()
    entry = spec.center_z(0)
    if not (cfg["initial_center_world_m"][2] > entry > cfg["target_center_world_m"][2]
            >= entry - spec.plate_thickness_m):
        raise ValueError("Start above the plate and finish inside the straight bore")


def compare(bore, free):
    for key in ("step", "time_s", "cmd_x_m", "cmd_y_m", "cmd_z_m"):
        if bore[key] != free[key]:
            raise RuntimeError(f"Mismatch in paired {key}")
    row = dict(bore)
    for key in ("x_m", "y_m", "z_m", "depth_m", "vx_m_s", "vy_m_s", "vz_m_s",
                "contacts", "constraint_norm_n"):
        row["free_" + key] = free[key]
    row["delta_depth_m"] = bore["depth_m"] - free["depth_m"]
    for name, keys in (("position_gap_m", ("x_m", "y_m", "z_m")),
                       ("velocity_gap_m_s", ("vx_m_s", "vy_m_s", "vz_m_s"))):
        row[name] = math.dist([bore[k] for k in keys], [free[k] for k in keys])
    return row


def plot_pair(rows, cfg, output):
    os.environ.setdefault("MPLCONFIGDIR", str(ROOT / ".tmp" / "matplotlib"))
    from matplotlib.figure import Figure
    from matplotlib import rc_context, font_manager

    def col(key):
        return np.array([r[key] for r in rows])

    t = col("time_s")
    font = next((f.name for f in font_manager.fontManager.ttflist if "Noto Sans CJK" in f.name), "DejaVu Sans")

    def tr(zh, en):
        return en if font == "DejaVu Sans" else zh

    with rc_context({"font.family": font, "axes.unicode_minus": False}):
        fig = Figure(figsize=(10, 8))
        axes = fig.subplots(4, 1, sharex=True, height_ratios=[2, 1.6, 1, 1])
        fig.subplots_adjust(left=.13, right=.96, top=.86, bottom=.09, hspace=.2)
        fig.text(.07, .94, tr("T08    同轴直孔与空场对照", "T08    Coaxial bore vs free space"), fontsize=19, weight="bold", color="#18344d")
        for ax, key, title in zip(axes, ["depth_m", "vz_m_s", "delta_depth_m", "constraint_norm_n"],
                                 tr(["销尖深度  (mm)", "世界系 Vz  (mm/s)", "深度差  (µm)", "约束力  (N)"],
                                    ["Depth (mm)", "Vz (mm/s)", "Depth gap (µm)", "Constraint (N)"])):
            ax.spines[:].set_visible(False)
            ax.grid(color="#e2ebf0")
            ax.axvspan(cfg["move_duration_s"], t[-1], color="#e1f5ef")
            ax.set_ylabel(title)
            ax.set_xlim(0, t[-1])
            if key in ("depth_m", "vz_m_s"):
                ax.plot(t, col("free_"+key)*1000, color="#007f78", lw=3, label=tr("空场", "Free"))
                ax.plot(t, col(key)*1000, color="#ffae43", lw=1.6, ls="--", label=tr("直孔", "Bore"))
            else:
                ax.plot(t, col(key)*(1e6 if key=="delta_depth_m" else 1), color="#225682")
        axes[0].axhline(0, color="#637691", ls=":", label=tr("孔口平面", "Entrance"))
        axes[0].legend(ncol=3, loc="lower left", bbox_to_anchor=(0,1), frameon=False)
        axes[-1].set_xlabel(tr("仿真时间  (s)", "Time (s)"))
        fig.savefig(output, dpi=145)
