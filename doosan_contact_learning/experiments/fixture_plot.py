"""One section and the measured top-view contact locations for a diagonal probe."""
import os

import numpy as np

from .records import ROOT


def plot_fixture(spec, samples, output):
    os.environ.setdefault("MPLCONFIGDIR", str(ROOT / ".tmp" / "matplotlib"))
    from matplotlib import font_manager, rc_context
    from matplotlib.figure import Figure
    from matplotlib.patches import Rectangle, Circle

    cjk = next((f.name for f in font_manager.fontManager.ttflist
                if f.name.startswith("Noto Sans CJK")), None)

    def tr(zh, en):
        return zh if cjk else en

    row, contacts = min(samples, key=lambda s: abs(s[0]["depth_m"] - spec.plate_thickness_m/2))
    xy = np.array([row["x_m"], row["y_m"]])*1000
    r, R = spec.peg_radius_m*1000, spec.bore_radius_m*1000
    t, w, length = spec.plate_thickness_m*1000, spec.wall_m*1000, spec.peg_length_m*1000
    navy, teal, orange, muted = "#18344D", "#007C78", "#CF5424", "#577083"
    with rc_context({"font.family": cjk or "DejaVu Sans", "font.size": 10,
                     "axes.unicode_minus": False, "text.color": navy,
                     "xtick.color": muted, "ytick.color": muted, "axes.labelcolor": navy}):
        fig = Figure(figsize=(11.5, 6.6), facecolor="white")
        section, top, trace = fig.subplots(1, 3, width_ratios=[1, 1.35, 1])
        fig.subplots_adjust(left=.062, right=.97, bottom=.17, top=.77, wspace=.36)
        fig.text(.045, .915, tr("直孔静态接触扫描", "Static straight bore scan"), fontsize=20, weight="bold")
        fig.text(.95, .92, "T07    /    MUJOCO", color=teal, ha="right", weight="bold")
        fig.text(.045, .856, tr("孔壁分段", "Segments") + f"   {spec.segments}       |       "
                 + tr("径向间隙", "Radial clearance") + f"   {R-r:g} mm       |       "
                 + tr("偏移", "Offset") + f"   1.2c   /   45°       |       "
                 + tr("图示深度", "Depth") + f'   {1000*row["depth_m"]:g} mm', color=muted)
        for ax in (section, top, trace):
            ax.spines[:].set_visible(False)
            ax.set_axisbelow(True)
            ax.grid(color="#e1ebf2")
            ax.tick_params(length=0, pad=5)
        section.set_title(tr("沿偏移方向的纵截面", "Section along offset"), pad=14)
        section.axhline(t/2, color=muted, ls="--", lw=1)
        for start in (-R-w, R):
            section.add_patch(Rectangle((start, -t/2), w, t, color="#9ab2c7"))
        section.add_patch(Rectangle((np.linalg.norm(xy)-r, t/2-row["depth_m"]*1000),
                                    2*r, length, fc="#b8e6df", ec=teal))
        section.set(xlabel="u  (mm)", ylabel="Z  (mm)", xlim=(-R-w-2, R+w+2),
                    ylim=(-t/2-2, t/2+length+1), aspect="equal")
        top.set_title(tr("俯视投影与接触点", "Projected contacts"), pad=14)
        for radius, color in ((R+w, "#9ab2c7"), (R, "white")):
            top.add_patch(Circle((0, 0), radius, color=color))
        top.add_patch(Circle(xy, r, fc="#b8e6df", ec=teal))
        top.plot(*xy, "+", color=teal, ms=10)
        top.plot(0, 0, "+", color=navy, ms=10)
        if contacts:
            points = np.array(contacts)*1000
            top.scatter(*points[:, :2].T, color=orange, edgecolor="white", zorder=4, s=32)
            section.scatter((points[:, 0]+points[:, 1])/np.sqrt(2), points[:, 2], color=orange,
                            edgecolor="white", zorder=4, s=32)
        extent = R+w+1
        top.set(xlabel="X  (mm)", ylabel="Y  (mm)", xlim=(-extent, extent),
                ylim=(-extent, extent), aspect="equal")
        trace.set_title(tr("最大几何穿入量", "Max penetration"), pad=14)
        depth = [a["depth_m"]*1000 for a, _ in samples]
        overlap = [a["penetration_m"]*1000 for a, _ in samples]
        trace.axvline(0, color=muted, ls="--", lw=1)
        trace.plot(depth, overlap, ".-", color=orange, ms=4)
        trace.set(xlabel=tr("销尖深度  (mm)", "Tip depth  (mm)"), ylabel="mm")
        fig.text(.045, .045, tr("轮廓为名义尺寸，橙色点为 MuJoCo 接触位置。独立静态摆位不表示动态载荷。",
                                "Nominal outlines and computed contact points. Static poses do not predict dynamic loads."), color=muted)
        fig.savefig(output, dpi=145)
