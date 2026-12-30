"""Plot archived A5 proportions, measured marginal error pairs and the new S1 routing scans."""
import csv
import json
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle,Patch
from matplotlib.lines import Line2D
import numpy as np
from b34_phase_design import A5, OUT, DESIGN, NAMES, WIDTHS

INK="#16304a"
BLUE="#0769bc"
RED="#bb304c"
GOLD="#bc6508"
PHASES=("I","II","III","IV","V")
COLORS=("#6955a4","#25998b","#3970b3","#f49531","#dce5ed")
ROUTES=("#13796f","#5488ca","#b45040")
MODES=("median10","mean10","single")


def panels():
    with A5.open(encoding="utf8") as f:
        rows=[r for r in csv.DictReader(f) if r["budget"]=="calibrated_preload50_budget"
              and r["method"]=="F2_compliant_convex"]
    for group in ("G2_1.2","G4_1.2","D13"):
        items=[r for r in rows if r["group"]==group]
        if len(items)!=42 or any(sum(int(r[k]) for k in PHASES)!=int(r["n"]) for r in items):
            raise ValueError("Invalid A5 phase counts")
        yield items


def draw():
    data=json.loads((OUT/"b34_clearance_design.json").read_text())
    pairs=data["budgets"]
    plt.rcParams.update({"font.size":10,"text.color":INK,"axes.labelcolor":INK,
                       "axes.edgecolor":"#98a9bb","xtick.color":INK,"ytick.color":INK})
    fig=plt.figure(figsize=(16,10.5),facecolor="white")
    fig.text(.05,.949,"B3.4    /    From measured vision errors to slot design",size=23,weight="bold")
    fig.text(.05,.91,"S1-A5   •   F2 compliant, calibrated preload budget. Each stacked bar gives the five phase shares at a sampled grid point.",size=12)
    handles=[Patch(color=c,label=k+"   "+n) for k,c,n in zip(PHASES,COLORS,
                ("Both","Vision","Force","Fusion required","Abstain"))]
    handles.extend([Line2D([],[],ls="",marker=m,color=c,label=l) for m,c,l in
                    [("o",BLUE,"A   P95"),("s",RED,"B   maximum"),("D",GOLD,"C   linear maximum")]])
    fig.legend(handles=handles,ncol=8,loc="center",bbox_to_anchor=(.494,.872),frameon=False,handlelength=1.3)
    for i,(items,title) in enumerate(zip(panels(),("G2   /   D outer slot, 1.2 mm",
                                      "G4   /   original cut rectangle, 1.2 mm","D13   /   historical reference"))):
        ax=fig.add_axes([.059+.319*i,.551,.277,.249])
        ax.set_title(title,loc="left",weight="bold",color=INK,pad=11)
        ax.axvspan(0,.6,color="#f6f2e8",zorder=0)
        for row in items:
            x=float(row["radius"])
            y=float(row["angle"])
            left=x-.153
            for ph,col in zip(PHASES,COLORS):
                width=.306*int(row[ph])/int(row["n"])
                ax.add_patch(Rectangle((left,y-.082),width,.164,color=col,lw=0))
                left+=width
        for prefix,marker,col in [("A_","o",BLUE),("B_","s",RED),("C_linear_B_","D",GOLD)]:
            for mode in MODES:
                ax.scatter(*pairs[prefix+mode],s=37,marker=marker,c=col,edgecolor="white",linewidth=.6,zorder=4)
        ax.set(xlim=(0,4.24),ylim=(.06,3.25),xticks=[0,.6,1,1.5,2,2.5,3,4],
               yticks=[.25,.5,1,1.5,2,3],xlabel="Translation radius (mm)")
        if i==0:
            ax.set_ylabel("Yaw half-width (deg)")
    fig.text(.05,.461,"A5 starts at 0.60 mm. Points in the tan band are outside its sampled range. No new force phase is inferred.",size=11)
    ax=fig.add_axes([.06,.12,.40,.262])
    ax.set_title("B3.3 error pairs   /   single, mean and median",loc="left",weight="bold",color=INK,pad=15)
    ax.grid(color="#e2e9ee",lw=.8)
    ax.set_axisbelow(True)
    ax.set(xlim=(.16,1.28),ylim=(.85,2.15),ylabel="Yaw half-width (deg)",xlabel="Translation radius (mm)")
    for j,(mode,m,label) in enumerate(zip(MODES,("o","s","^"),("Median","Mean","Single"))):
        for prefix,c in [("A_",BLUE),("B_",RED),("C_rss_B_",INK),("C_linear_B_",GOLD)]:
            ax.scatter(*pairs[prefix+mode],c=c,s=71,marker=m,edgecolor="white",linewidth=.6,zorder=5)
        path=np.array([pairs[p+mode] for p in ("B_","C_rss_B_","C_linear_B_")])
        ax.plot(*path.T,lw=1,color="#8096a9",ls="--")
    ax.legend(handles=[Line2D([],[],marker=m,ls="",color=INK,label=v) for m,v in
               zip(("o","s","^"),("Median","Mean","Single"))],loc="lower right",frameon=False,ncol=3,
               columnspacing=.6,handletextpad=.2,fontsize=9)
    fig.text(.06,.046,"Blue P95   /   Red max   /   Navy RSS max   /   Amber linear max",size=10)
    ax=fig.add_axes([.579,.12,.37,.262])
    ax.set_title("PG-3T   /   nominal routes at 1.126 mm, 1.990°",loc="left",weight="bold",color=INK,pad=15)
    labels=[]
    for k,name in enumerate(NAMES):
        for j,w in enumerate(WIDTHS):
            y=5-3*k-j
            labels.append(f"{name}   ·   {w:.1f} mm")
            ts=data["parts"][name]["scans"][DESIGN][str(w)]["tiers"]
            for x,t in zip(data["clearance_grid_mm"],ts):
                ax.add_patch(Rectangle((x-.048,y-.38),.096,.76,facecolor=ROUTES[t-1]))
            for slot in data["parts"][name]["slots"]:
                if slot["w_mm"]==w:
                    ax.scatter(slot["c_mm"],y,marker="*",s=130,c="white",edgecolor=INK,linewidth=.65)
    ax.set(yticks=range(5,-1,-1),yticklabels=labels,xlim=(.33,3.07),ylim=(-.56,5.56),
           xticks=[.4,.6,1,1.5,2,2.5,3],xlabel="One-sided clearance c (mm)")
    ax.axhline(2.5,lw=.8,color="#95a6b8")
    fig.legend(handles=[Patch(color=c,label=l) for c,l in zip(ROUTES,("T1 direct","T2 M4","T3 multi"))]+
               [Line2D([],[],marker="*",ls="",color=INK,label="Selected")],
               loc="center",bbox_to_anchor=(.75,.049),ncol=4,frameon=False,columnspacing=1.25)
    fig.text(.05,.012,"Rows show entrance bevel width. D Tier 3 requires a separate mouth gauge. All tiers are conditional on the specified error budget.",size=9,color="#435e72")
    dest=OUT/"figures"
    dest.mkdir(exist_ok=True)
    from io import BytesIO
    buffer=BytesIO()
    fig.savefig(buffer,format="png",dpi=165)
    png=buffer.getvalue()
    pixels=bytearray(png[:8])
    i=8
    while i<len(png):
        end=i+12+int.from_bytes(png[i:i+4],"big")
        if png[i+4:i+8] in (b"IHDR",b"IDAT",b"IEND"):
            pixels.extend(png[i:end])
        i=end
    (dest/"b3_vision_on_phase_diagram.png").write_bytes(pixels)
    plt.close(fig)


if __name__=="__main__":
    draw()
