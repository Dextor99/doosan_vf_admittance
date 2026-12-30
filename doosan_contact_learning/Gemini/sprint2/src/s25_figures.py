"""Report plots from relative numeric data. The only image overlay is synthetic."""
import cv2
import numpy as np
import matplotlib
matplotlib.use("Agg")
from matplotlib import pyplot as plt
from s25_yaw_ablation import OUT,g

FIG=OUT/"figures"
COLORS=("#21465e","#a35800","#048278","#8e499c")


def save(fig,name):
    FIG.mkdir(exist_ok=True)
    fig.canvas.draw()
    image=cv2.cvtColor(np.asarray(fig.canvas.buffer_rgba()),cv2.COLOR_RGBA2BGR)
    assert cv2.imwrite(str(FIG/(name+".png")),image)
    plt.close(fig)


def style():
    plt.rcParams.update({"font.size":10,"axes.spines.top":False,"axes.spines.right":False,
                         "axes.titleweight":"bold","axes.labelcolor":"#243f53",
                         "text.color":"#17344b","axes.edgecolor":"#90a4b4"})


def synthetic():
    import s25_synthetic as s
    style()
    cv2.setNumThreads(1)
    fig,axes=plt.subplots(2,4,figsize=(13,7.6),dpi=145)
    fig.subplots_adjust(left=.04,right=.98,top=.85,bottom=.1,hspace=.27,wspace=.06)
    fig.suptitle("R84    /    Hole-free pentagon at 282 mm     •     synthetic RGB-D only",fontsize=17,y=.97)
    out={}
    for j,v in enumerate((0,2)):
        rows=[]
        for i in range(len(s.ANGLES)):
            r,img=s.evaluate(i,v)
            rows.append(r)
            select=(0,3,7,9)
            if i in select:
                ax=axes[j,select.index(i)]
                ax.imshow(img[:,:,::-1])
                ax.set_axis_off()
                ax.set_title(f"{s.ANGLES[i]:g}°   |   {r['xy']:.3f} mm, {r['yaw']:+.3f}°",size=10)
        out["C"+str(v)]=rows
    fig.text(.02,.695,"C0 = C1",rotation=90,va="center",weight="bold")
    fig.text(.02,.27,"C2 = C3",rotation=90,va="center",weight="bold")
    fig.text(.05,.04,"Yellow: ground truth    /    Green: fit (overlap hides yellow)    /    10% missing top depth    /    No physical accuracy claim",size=11)
    save(fig,"r84_synthetic_overlay")
    return out


def plots(report):
    style()
    history=report["variants"]
    ids=report["swap"]["P01"]["indices"]
    frames=[x for x in history["C0"]["frames"] if x["point"]=="P01" and x["frame"] in ids]
    fig,axes=plt.subplots(2,3,figsize=(13,7.1),dpi=145)
    fig.subplots_adjust(left=.08,right=.98,top=.82,bottom=.14,hspace=.4,wspace=.22)
    fig.suptitle("P01    /    Frozen v2.1 energy at fixed fitted XY",fontsize=17,y=.96)
    for row,x in enumerate(frames):
        for col,(key,title) in enumerate(zip(("all","outer","chamfer"),("All contours","Outer only","Two chamfers"))):
            ax=axes[row,col]
            profile=x["profiles"][key]
            y=np.array(profile["cost"])
            ax.plot(g.OFFSETS,y,color=COLORS[col],lw=1.6)
            ax.axvline(0,color="#acb9c1",ls="--",lw=.85)
            # Show distinct basins as well as recording all unsmoothed minima.
            valleys=profile["offsets_deg"]
            pos=valleys[:1]+[a for a in valleys[1:] if abs(a-valleys[0])>=1.][:1]
            ax.scatter(pos,np.interp(pos,g.OFFSETS,y),s=34,color="#d63041",zorder=4)
            ax.set_title(title+"    /    "+(f"Δ {np.diff(np.interp(pos,g.OFFSETS,y))[0]:.4f}"
                         if len(pos)==2 else "no separate rival"),size=11)
            if not col:
                ax.set_ylabel(f"Frame {x['frame']}   •   cost")
            ax.grid(alpha=.15)
    fig.text(.5,.064,"Yaw offset (deg)    /    step 0.05°    /    red marks lowest valley and best rival at least 1° away (diagnostic only)",ha="center")
    save(fig,"yaw_landscape_p01")
    fig,axes=plt.subplots(4,1,figsize=(15,9),dpi=145,sharex=True)
    fig.subplots_adjust(left=.068,right=.98,top=.885,bottom=.11,hspace=.41)
    fig.suptitle("B3.3    /    Per-frame yaw residuals relative to each main-grid median (deg)",fontsize=17,y=.963)
    for j,(k,m) in enumerate(history.items()):
        ax=axes[j]
        r=m["frames"]
        y=np.array([z["diagnostic_yaw"] for z in r])
        ok=np.array([z["accepted"] for z in r])
        xx=np.arange(len(r))
        for i in range(0,280,10):
            if r[i]["point"].startswith("C"):
                ax.axvspan(i-.5,i+9.5,color="#def1f1")
            elif (i//10)%2:
                ax.axvspan(i-.5,i+9.5,color="#f2f4f8")
        ax.axhline(0,color="#728aa1",lw=.7)
        ax.scatter(xx[ok],y[ok],color=COLORS[j],s=10)
        ax.scatter(xx[~ok],np.clip(y[~ok],-3,3),marker="x",s=20,color="#ce3149")
        ax.set(ylim=(-max(3.2,abs(y[ok]).max()+.15),max(3.2,abs(y[ok]).max()+.15)),
               xlim=(-1,280),ylabel=k)
        ax.set_title(f"{m['all_frames']['accepted']}/280 accepted     •     grid spans > 1°: {m['within_yaw']['switches']}     •     {sum((~ok)&(abs(y)>3))} clipped rejects",size=10,loc="left")
    axes[-1].set_xticks(np.arange(4.5,280,10),[x["point"] for x in r[::10]],fontsize=8)
    fig.text(.07,.04,"Ten consecutive frames per band. Teal bands are center repeats. Red crosses show rejected diagnostics clipped at ±3° and excluded from statistics.")
    save(fig,"yaw_ablation_compare")
