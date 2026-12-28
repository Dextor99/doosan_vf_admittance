"""Four-panel paper figure from the audited public aggregates only."""
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Patch
from matplotlib.ticker import PercentFormatter
import numpy as np

from .a5_protocol import read
from .a6_evidence import load
from .s1_boundary_run import OUT, PG, RIGID, SIMPLE

INK, TEAL, BLUE, SLATE, RUST = "#132e42","#00796c","#3362a0","#8295aa","#bd4828"
GOLD = "#bb7709"


def panel(ax, title, line):
    ax.text(0,1.22,title,transform=ax.transAxes,fontsize=14,fontweight="bold",color=INK)
    ax.text(0,1.105,line,transform=ax.transAxes,fontsize=10.5,color="#446176")
    ax.spines[["top","right","left"]].set_visible(False)
    ax.spines["bottom"].set_color("#b9cbd5")
    ax.grid(axis="y",color="#dfe8ee",linewidth=.8)
    ax.set_axisbelow(True)
    ax.tick_params(length=0,pad=7,labelcolor=INK)


def bars(ax, keys, offsets, labels):
    x=np.arange(len(keys))
    for shift,block,col in offsets:
        y=[100*b[k]/b["n"] for b,k in zip(block,keys)]
        ax.bar(x+shift,y,width=.22,color=col,zorder=3)
        for i,(b,k) in enumerate(zip(block,keys)):
            ax.text(i+shift,y[i]+2,str(b[k]),ha="center",color=INK,fontsize=10)
    ax.set(ylim=(0,116),xticks=x,xticklabels=labels,yticks=[0,25,50,75,100])
    ax.yaxis.set_major_formatter(PercentFormatter(decimals=0))


def draw():
    data=read(OUT/"metrics.json")["cells"]
    thresholds=[a for a in load(OUT/"threshold_sensitivity.csv") if a["scope"]=="B-Band"]
    plt.rcParams.update({"font.size":11,"text.color":INK,"font.family":"DejaVu Sans"})
    fig,((a,b),(c,d))=plt.subplots(2,2,figsize=(14.8,9.7))
    fig.subplots_adjust(left=.07,right=.965,top=.795,bottom=.141,wspace=.24,hspace=.81)
    fig.text(.044,.951,"Where geometry changes the probing decision",size=21,weight="bold")
    fig.text(.045,.907,"304 fresh starts   /   paired within each start   /   simulation",size=12)
    palette=[(SIMPLE,"Scalar",SLATE),(RIGID,"Rigid",BLUE),(PG,"PG-3T",TEAL)]
    fig.legend(handles=[Patch(color=col,label=text) for _,text,col in palette],
               frameon=False,ncol=3,bbox_to_anchor=(.965,.962),loc="upper right")
    a1=data["BY1_G2_small_yaw"]
    a2=data["BY2_G2_large_yaw"]
    panel(a,"A    Yaw uncertainty  ·  G2","Strict centering (S), counts out of 32. Same clearance, bevel and radius.")
    bars(a,["S","S"],[(i*.245,[a1[m],a2[m]],col)
                             for i,(m,_,col) in zip((-1,0,1),palette)],
         [f"±0.25°   /   {a1[PG]['T2']} single probes",f"±1.50°   /   {a2[PG]['T2']} single probes"])
    a.text(0,-.247,"Probe counts refer to PG-3T. All three policies seated every part without side load.",
           transform=a.transAxes,fontsize=9.6)
    shape=[data["BS1_G2"],data["BS2_G4"],data["BS3_G5"]]
    panel(b,"B    CAD shape  ·  fixed uncertainty","Each pair shows scalar and PG-3T counts out of 32. Rigid follows PG-3T.")
    for i,k in enumerate(["P","S","overload"]):
        for j,cell in enumerate(shape):
            x=i*4+j
            for m,dx,col in ((SIMPLE,-.18,SLATE),(PG,.18,TEAL)):
                n=cell[m][k]
                b.bar(x+dx,n,.34,color=col)
                b.text(x+dx,n+.85,str(n),ha="center",color=INK,size=9)
    b.set(xticks=[4*i+j for i in range(3) for j in range(3)],
          xticklabels=["G2","G4","G5"]*3,ylim=(0,37),yticks=[0,8,16,24,32])
    for x,label in zip([1,5,9],["Seated (P)","Strict (S)","Overload ↓"]):
        b.text(x,-.225,label,transform=b.get_xaxis_transform(),ha="center",size=10,weight="bold")
    panel(c,"C    Switching threshold  ·  G2","Same 96 M4 and fixed-probe pairs replayed at five thresholds.")
    tau=[v["tau"] for v in thresholds]
    c.axvspan(.495,.505,color="#e5edf2")
    for k,name,col,marker in [("P","P",BLUE,"o"),("N","N",TEAL,"s"),("S","S",GOLD,"^"),
                              ("overload","Overload",RUST,"D")]:
        c.plot(tau,[100*v[k]/v["n"] for v in thresholds],marker=marker,ms=6,
               label=name,lw=2,color=col)
    c.set(xticks=tau,xticklabels=[f"{v:.2f}" for v in tau],ylim=(-4,105),yticks=[0,25,50,75,100])
    c.yaxis.set_major_formatter(PercentFormatter(decimals=0))
    c.legend(frameon=False,ncol=4,loc="upper center",bbox_to_anchor=(.5,-.125),
             fontsize=10,columnspacing=1.45)
    comp=data["B-Comp"]
    t0,t1=comp[RIGID],comp[PG]
    panel(d,"D    Compliance  ·  three shapes","Counts out of 48. Scalar and rigid each probe once. PG-3T skips probing.")
    keys=["P","N","S","overload"]
    bars(d,keys,[(i*.245,[comp[m]]*4,col) for i,(m,_,col) in zip((-1,0,1),palette)],
         ["Seated","No side load","Strict","Overload ↓"])
    d.text(0,-.247,f"Mean cycle   {t0['mean_s']:.2f} s → {t1['mean_s']:.2f} s     /     "
           f"{100*(1-t1['mean_s']/t0['mean_s']):.1f}% shorter     /     zero probes in {t1['T1']}/48",
           transform=d.transAxes,fontsize=10.3,weight="bold",color=TEAL)
    fig.text(.045,.027,"P   physical seating        N   seating without side load        S   strict geometric margin        "
             "Overload   force > 12 N or moment > 0.5 N·m",fontsize=10.2,color="#446176")
    fig.savefig(OUT/"figures/boundary_ablation.png",dpi=190,facecolor="white")
    plt.close(fig)


if __name__=="__main__":
    draw()
