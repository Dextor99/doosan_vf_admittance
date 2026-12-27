"""Theorem 2 reference curves and matched simulation figures."""
from functools import lru_cache

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.patches import Patch, Rectangle
import matplotlib.patheffects as effects
import numpy as np

from .a2_geometry import FIXTURES, tolerance
from .a4_protocol import D13
from .a5_grid import PHASES
from .a5_protocol import (ANGLES, CAL, CAPS, CONTROLS, FUSION, GROUPS, OUT, RADII)
from .continuous_fusion import PHI, common_lp, rigid_constraints, vertices

COLORS = ["#5a56a6", "#328a83", "#2978b6", "#f59734", "#e1e7ee"]
INK = "#162e45"
DEST = OUT/"figures"


@lru_cache(maxsize=5)
def curves(j):
    """Centered disk, phi=0 and 8 mm stroke. Yaw ceilings maximize over PHI."""
    fixture = D13 if j < 0 else FIXTURES[j]
    limits = []
    for raw in (False, True):
        lo, hi = 0., 8.
        for _ in range(21):
            mid = (lo+hi)/2
            n, b = rigid_constraints(fixture, -mid, mid)
            if raw:
                b[:, :len(n)-(16 if j<0 else 0)] += tolerance(fixture.outer)
                if j<0:
                    b[:, -16:] += tolerance(fixture.inner)*np.cos(np.pi/16)
            if any(len(vertices(n, rhs)) for rhs in b):
                lo = mid
            else:
                hi = mid
        limits.append(lo)
    ys = np.linspace(0.,limits[0],51)
    xs = []
    for a in ys:
        n,b = rigid_constraints(fixture,-a,a)
        # Even before stroke clipping, the whole centered Q is inside the 8 mm disk.
        rhs = b[PHI==0][0]
        poly = vertices(n, rhs)
        if not len(poly) or np.linalg.norm(poly,axis=1).max()>8.:
            raise ValueError("centered reference out of range")
        xs.append(common_lp(n, rhs, np.zeros((1,2)))[0][2])
    return limits, np.array(xs), ys


def phase_plot(grid):
    fig, axes = plt.subplots(5,2,figsize=(13,15))
    fig.subplots_adjust(left=.105,right=.973,bottom=.078,top=.89,hspace=.52,wspace=.15)
    fig.text(.05,.963,"S1-A5    |    Where does contact change the decision?",size=20,weight="bold",color=INK)
    fig.text(.05,.94,"Calibrated 50-frame budget     /     Stacked widths show phase shares within each cell. Numbers count phase IV windows.",size=11)
    handles = [Patch(color=c,label=p+"  "+s) for p,s,c in zip(PHASES,
               ("Both", "Vision", "Force", "Fusion required", "Abstain"),COLORS)]
    handles.extend([Line2D([],[],color=INK,label="Sufficient radius"),
                    Line2D([],[],color="#b33045",ls="--",label="CAD yaw limit")])
    fig.legend(handles=handles,loc="center",bbox_to_anchor=(.51,.916),ncol=7,frameon=False,
               columnspacing=1.25,handlelength=1.3,fontsize=10)
    lookup = {(r["group"], r["method"], r["radius"],r["angle"]):r for r in grid if r["budget"]==CAL}
    x = np.r_[.4,(np.array(RADII[:-1])+RADII[1:])/2,4.5]
    y = np.r_[.125,(np.array(ANGLES[:-1])+ANGLES[1:])/2,3.5]
    for k,(j,g) in enumerate(GROUPS.items()):
        limits, xs, ys = curves(j)
        for i,(m,cap) in enumerate(CAPS.items()):
            ax = axes[k,i]
            for u,r in enumerate(RADII):
                for v,a in enumerate(ANGLES):
                    row = lookup[g,m,r,a]
                    left, height = x[u]+.012, y[v+1]-y[v]-.025
                    for p,c in zip(PHASES,COLORS):
                        width = row[p+"_rate"]*(x[u+1]-x[u]-.024)
                        if width:
                            ax.add_patch(Rectangle((left,y[v]+.012),width,height,fc=c,ec="none"))
                        left += width
                    if row["IV"]:
                        ax.text((x[u]+x[u+1])/2,(y[v]+y[v+1])/2,str(int(row["IV"])),
                                color=INK,weight="bold",size=8,ha="center",va="center",
                                path_effects=[effects.withStroke(linewidth=2,foreground="white")],zorder=6)
            ax.plot(xs+cap,ys,color=INK,lw=1.6,path_effects=[effects.withStroke(linewidth=3,foreground="white")])
            ax.axhline(limits[1],color="#b33045",ls="--",lw=1.4)
            tag = "D13   3 mm" if j<0 else g.replace("_","   ")+" mm"
            ax.set_title(f"{tag}     /     {m[:2]}    +{cap:g} mm      /     n = {int(row['n'])}",
                         loc="left",weight="bold",fontsize=10,color=INK,pad=6)
            ax.set_title(f"{limits[1]:.2f}°",loc="right",color="#b33045",size=10,pad=6)
            ax.set_xticks(RADII)
            ax.set_yscale("function", functions=(lambda y: np.sqrt(np.maximum(y, 0)), np.square))
            ax.set_yticks([*ANGLES,5.] if j<0 else ANGLES)
            ax.set(xlim=(0,4.55),ylim=(.09,5.55 if j<0 else 3.6))
            ax.tick_params(labelsize=8,length=2)
            if k==4:
                ax.set_xlabel("Visual translation radius (mm)")
            for spine in ("top","right"):
                ax.spines[spine].set_visible(False)
    fig.text(.027,.49,"Visual yaw half-width (degrees)",rotation=90,va="center",fontsize=12)
    fig.text(.05,.021,"Curves use a centered, leveled part with fixture margins. Dashed lines omit those margins. White areas are outside the sampled grid.",size=10)
    fig.savefig(DEST/"phase_diagram_2d.png",dpi=165)
    plt.close(fig)


def closed_plot(regimes):
    fig, axes = plt.subplots(1,3,figsize=(14,7.8))
    fig.subplots_adjust(left=.14,right=.985,top=.78,bottom=.18,wspace=.1)
    fig.text(.04,.935,"S1-A5    |    Closed-loop outcomes by visual accuracy",size=20,weight="bold",color=INK)
    fig.text(.04,.885,"Each bar uses all paired windows. The open segment adds only successes from separate simulations after abstention.",size=11)
    colors = ["#196389","#208677","#cd742a"]
    labels = ["M1 vision","M1 prior","M2 wrench + yaw","M3 fixed","M4 adaptive","Force only","F1 rigid","F2 compliant"]
    for i,(regime,n,caption) in enumerate((("R1",128,"1.5 mm   /   ±0.5°"),("R2",112,"2 mm   /   ±1°"),("R3",48,"3.5 mm   /   ±0.5°"))):
        ax = axes[i]
        ax.axhspan(5.5,7.55,color="#f0f4f7")
        for j,m in enumerate(CONTROLS+FUSION):
            s = regimes[regime]["methods"][m]
            for h,color in enumerate(colors):
                y = j+.24*(h-1)
                x = 100*s["strict"][h]/n
                full = 100*s["with_fallback"][h]/n
                ax.barh(y,x,height=.18,color=color)
                if full>x:
                    ax.barh(y,full-x,left=x,height=.18,edgecolor=color,facecolor="white",lw=.9)
        ax.set_yticks(range(8),labels if i==0 else [])
        ax.set(ylim=(7.55,-.55),xlim=(0,101),xticks=[0,25,50,75,100],xlabel="Success (%)")
        ax.set_title(f"{regime}    {caption}    (n={n})",color=INK,weight="bold",size=12,pad=10)
        ax.set_axisbelow(True)
        ax.grid(axis="x",color="#dae2ea")
        ax.tick_params(length=0,pad=5)
        ax.spines[["top","right","left"]].set_visible(False)
    handles = [Patch(color=c,label=s) for c,s in zip(colors,("Physically seated","No side load","Fixture strict"))]
    handles.append(Patch(facecolor="white",edgecolor=INK,label="Fallback only"))
    fig.legend(handles=handles,loc="center",bbox_to_anchor=(.52,.06),ncol=4,frameon=False)
    fig.savefig(DEST/"closed_loop_regimes.png",dpi=160)
    plt.close(fig)


def draw(grid, regimes):
    DEST.mkdir(exist_ok=True)
    phase_plot(grid)
    closed_plot(regimes)
