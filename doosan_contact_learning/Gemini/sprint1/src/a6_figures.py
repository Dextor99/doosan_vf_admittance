"""A6 paired results with explicit denominators and cumulative stopping curves."""
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
import numpy as np

from .a6_gsp import ALL, BLIND, F1, F2, NO
from .a6_protocol import OUT

DEST = OUT/"figures"
INK = "#112d46"
SUB = "#466074"
TITLES = ("C0   /   0.6 mm vision", "H1   /   3.5 mm vision", "H2   /   2 mm vision")
MODES = ("C0","H1","H2")
NAMES = ("M1 vision","M1 prior","M4 adaptive","Fixed probe","F1 rigid","F2 compliant","F2 height only")
HUES = ("#166290","#157d6b","#c57921","#bb4355")
SERIES = {F1:("#1a5d8e","o","F1 rigid"),F2:("#008574","s","F2 compliant"),
          NO:("#bf7223","^","F2 height only"),BLIND:("#795098","D","Fixed probe")}


def style(ax):
    ax.tick_params(labelsize=9,length=0,pad=6,colors=INK)
    ax.set_axisbelow(True)
    ax.spines[["right","top","left"]].set_visible(False)
    ax.spines["bottom"].set_color("#cbd6df")


def comparison(cells):
    fig,axes = plt.subplots(3,4,figsize=(15,10))
    fig.subplots_adjust(left=.145,right=.975,top=.80,bottom=.095,hspace=.30,wspace=.23)
    fig.text(.045,.945,"S1-A6    |    Assembly outcomes and overloads",size=20,color=INK,weight="bold")
    fig.text(.045,.913,"Bars use all matched cases. Solid segments include issued actions only. Hatched segments add separate fallback outcomes.",
             size=11,color=SUB)
    for i,cond in enumerate(MODES):
        block = [cells[cond+"/"+m] for m in ALL]
        denom = block[0]["n"]
        for j,color in enumerate(HUES):
            ax = axes[i,j]
            style(ax)
            ax.grid(axis="x",color="#e0e9ef")
            for y,d in enumerate(block):
                if j==3:
                    a,b = d["load"]-d["fallback_load"],d["load"]
                else:
                    a,b = d["strict"][j],d["with_fallback"][j]
                ax.barh(y,100*a/denom,.58,color=color)
                if b>a:
                    ax.barh(y,100*(b-a)/denom,.58,left=100*a/denom,facecolor="white",
                            edgecolor=color,hatch="////",linewidth=.65)
                ax.text(103,y,str(b) if a==b else f"{a}+{b-a}",color=INK,size=8.5,va="center")
            ax.set(xlim=(0,134),ylim=(6.65,-.65),xticks=[0,25,50,75,100])
            ax.set_yticks(range(7),NAMES if not j else [])
            if not j:
                ax.text(-.01,1.03,TITLES[i]+f"   (n={denom})",fontsize=10,
                        transform=ax.transAxes,weight="bold",color=INK)
            if not i:
                ax.text(0,1.27,("P    Seated","N    No side load","S    Fixture strict","Overload stops")[j],
                        fontsize=12.5,transform=ax.transAxes,weight="bold",color=color)
    fig.text(.15,.034,"Axis in percent    /    Labels show counts (issued + fallback when applicable)    /    Lower overload is better.",
             color=SUB,fontsize=11)
    fig.savefig(DEST/"gsp_comparison.png",dpi=160)
    plt.close(fig)


def progress(cells):
    fig,axes = plt.subplots(3,3,figsize=(14,10))
    fig.subplots_adjust(left=.09,right=.98,top=.81,bottom=.095,wspace=.17,hspace=.32)
    fig.text(.045,.944,"S1-A6    |    How much does each probe resolve?",fontsize=20,weight="bold",color=INK)
    fig.text(.045,.911,"All curves retain stopped cases at their last value. Certification includes direct entry and phase II or IV clearance.",
             fontsize=11,color=SUB)
    for j,mode in enumerate(MODES):
        for i,ax in enumerate(axes[:,j]):
            style(ax)
            ax.grid(axis="y",color="#dce5ec")
            ax.set(xlim=(-.45,4.45),xticks=range(5),ylim=(-4,106),yticks=(0,25,50,75,100))
            if not i:
                ax.set_title(TITLES[j],loc="left",fontsize=12,weight="bold",color=INK,pad=10)
            if not j:
                ax.set_ylabel(("Remaining set (%)","Certified (%)","Cases (%)")[i],color=INK,labelpad=9)
            if i==2:
                ax.set_xlabel("Total probes",color=SUB)
            for h,(m,(color,marker,_)) in enumerate(SERIES.items()):
                d = cells[mode+"/"+m]
                if i==2:
                    ax.bar(np.arange(5)+(h-1.5)*.19,100*np.asarray(d["probe_histogram"])/d["n"],
                           width=.17,color=color)
                elif m!=BLIND:
                    y = [100*(p["area_mean"] if i==0 else p["certified"]/d["n"]) for p in d["progress"]]
                    ax.plot(range(5),y,marker=marker,ms=9-2*h,color=color,lw=2,
                            ls=("-","--",":")[h],mfc="white" if h!=2 else color,mew=1.6)
    fig.legend(handles=[Line2D([],[],marker=marker,color=c,label=l)
                        for c,marker,l in SERIES.values()],ncol=4,frameon=False,loc="center",
               bbox_to_anchor=(.5,.87),fontsize=11)
    fig.text(.09,.023,"Top and middle rows use completed probe count k. The fixed schedule has no evolving set and appears only in the distribution.",
             color=SUB,size=10)
    fig.savefig(DEST/"set_carving_progress.png",dpi=160)
    plt.close(fig)


def draw(metrics):
    DEST.mkdir(exist_ok=True,parents=True)
    with plt.rc_context({"font.family":"DejaVu Sans"}):
        comparison(metrics["conditions"])
        progress(metrics["conditions"])
