"""T09 radial section, projected contact positions and penetration."""
import os
from math import pi
import numpy as np
from .records import ROOT


def draw(spec, samples, output):
    os.environ.setdefault("MPLCONFIGDIR", str(ROOT / ".tmp" / "matplotlib"))
    from matplotlib import font_manager, rc_context
    from matplotlib.figure import Figure
    from matplotlib.patches import Polygon, Circle

    font = next((f.name for f in font_manager.fontManager.ttflist if "Noto Sans CJK" in f.name), "DejaVu Sans")
    def tr(zh, en):
        return en if font == "DejaVu Sans" else zh
    with rc_context({"font.family": font, "axes.unicode_minus": False}):
        fig = Figure(figsize=(12, 5.4))
        section, top, trace = fig.subplots(1, 3)
        fig.subplots_adjust(left=.075, right=.975, top=.75, bottom=.18, wspace=.38)
        fig.text(.05, .91, tr("T09    倒角孔接触检查", "T09    Chamfer contact"), fontsize=19, weight="bold", color="#193b55")
        fig.text(.05, .84, tr("沿 +X 偏移 1.2c，倒角末端的橙点为接触位置投影",
                              "Offset 1.2c along +X, throat section and projected contacts."), color="#55748a")
        for ax in (section, top, trace):
            ax.set_axisbelow(True)
            ax.grid(color="#e6edf2")
            ax.spines[:].set_visible(False)
        rows = [(r, pts) for r, pts in samples if r["direction_rad"] == 0 and r["offset_ratio"] == 1.2]
        r, pts = next((r, pts*1000) for r, pts in rows if r["depth_m"] == spec.axial_m)
        z = spec.plate_thickness_m*500
        h = z - spec.axial_m*1000
        x = r["x_m"]*1000
        radius = spec.peg_radius_m*1000
        wall = np.array(spec.vertices())[::2, ::2]*1000
        section.add_patch(Polygon(wall, color="#9fb7cc"))
        section.fill_between([0,x+radius], h, z+2, color="#9cddd5", alpha=.75)
        section.plot([0,x+radius,x+radius], [h,h,z+2], color="#007f78")
        section.set(xlim=(wall[0,0]-1,wall[2,0]+1), ylim=(h-1,z+1), aspect="equal",
                    xlabel="X  (mm)", ylabel="Z  (mm)", title=tr("孔口纵截面", "Entrance section"))
        theta = (np.arange(spec.segments)*2+1)*pi/spec.segments + spec.rotation_rad
        for i, color in [(3, "#7998b4"), (2, "#bcd1e2"), (1, "white")]:
            top.add_patch(Polygon(np.c_[np.cos(theta), np.sin(theta)]*wall[i,0]/np.cos(pi/spec.segments), color=color))
        top.add_patch(Circle((x,0),radius,fc="#9cddd5",ec="#007f78"))
        limit = wall[3,0]*1.12
        top.set(xlim=(-limit,limit), ylim=(-limit,limit), aspect="equal",
                xlabel="X  (mm)", ylabel="Y  (mm)", title=tr("俯视接触位置", "Contacts from above"))
        for ax, axis in [(section,2), (top,1)]:
            ax.scatter(pts[:,0],pts[:,axis],color="#da5d20",edgecolor="white",zorder=5)
        for ratio, color in [(.8,"#527898"), (1.2,"#007f78"), (2.,"#da5d20")]:
            line = [(v["depth_m"]*1000,v["penetration_m"]*1000) for v,_ in samples
                    if v["offset_ratio"] == ratio and v["direction_rad"] == 0 and 0 <= v["depth_m"] <= spec.axial_m]
            trace.plot(*zip(*line),color=color,label=f"{ratio:g}c",lw=2)
        trace.legend(frameon=False)
        trace.set(xlabel=tr("销尖深度  (mm)", "Depth (mm)"),ylabel="mm",title=tr("最大几何穿入量", "Max penetration"))
        fig.savefig(output,dpi=145)


def plot_forces(curves, output):
    from matplotlib.figure import Figure
    fig = Figure(figsize=(10, 5.8))
    left, right = fig.subplots(1, 2, width_ratios=[1.6, 1])
    fig.subplots_adjust(left=.09, right=.96, bottom=.15, top=.79, wspace=.33)
    fig.text(.06, .91, "T09    |    Dynamic approach at +1.2c", color="#193b55", fontsize=18, weight="bold")
    colours = ["#007f78", "#d36324", "#4760ad", "#963675"]
    for i, (name, rows) in enumerate(curves.items()):
        label = name.replace("chamfer_", "").replace("_", " / ")
        color = colours[i % len(colours)]
        t = [r["time_s"] for r in rows]
        force = [r["constraint_norm_n"] for r in rows]
        left.plot(t, force, lw=1, color=color, label=label)
        right.bar(i, max(force), color=color, width=.64)
        right.text(i, max(force), f"{max(force):.4f}", ha="center", va="bottom", fontsize=9)
    right.set_xticks(range(len(curves)), [k.replace("chamfer_", "").replace("_", "\n") for k in curves])
    right.margins(y=.18)
    left.set(xlabel="Simulation time (s)", ylabel="Constraint force norm (N)", title="Force history")
    right.set(title="Peak force (N)")
    left.legend(frameon=False)
    for ax in (left, right):
        ax.set_axisbelow(True)
        ax.grid(axis="y", color="#e6edf2")
        ax.spines[:].set_visible(False)
    fig.savefig(output, dpi=145)
