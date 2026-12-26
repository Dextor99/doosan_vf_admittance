"""Rebuild the development comparison from checked-in numeric evidence."""
from hashlib import sha256
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.ticker import MaxNLocator
from assembly_lab.studies import table
from .v70_projection import OUT,S4,read


def summarize():
    rows = read(OUT/"refinement.csv")
    lp = read(OUT/"upper.csv")
    if len(rows)!=48 or len(lp)!=4338:
        raise ValueError("incomplete source")
    summary = []
    for r in rows:
        if r["C"]!="exit":
            continue
        sub = [v for v in lp if (v["parent"],v["height"])==(r["parent"],r["height"])]
        np.testing.assert_allclose([float(v["yaw_center"]) for v in sub],np.linspace(-6,6,241))
        cap = max(float(v["upper_mm"]) for v in sub)
        if not float(r["best"])<=cap<.1:
            raise ValueError("inconsistent relaxation")
        summary.append(dict(**r,continuous_upper=cap))
    table(OUT/"exits.csv",summary)
    return summary


def draw():
    excluded = summarize()
    rows = read(S4/"results.csv")
    fig,axes = plt.subplots(2,2,figsize=(13,8.2))
    fig.subplots_adjust(left=.08,right=.97,bottom=.115,top=.845,hspace=.53,wspace=.23)
    fig.patch.set_facecolor("#fafbf9")
    dark,blue,red,teal = "#182e40","#326a99","#ad4832","#187569"
    fig.text(.06,.947,"D 件开发试验   /   观测、动作与几何筛选",fontsize=20,weight="bold",color=dark)
    fig.text(.06,.909,"16 个开发起点 × 3 档柱高    ·    48 组条件    ·    163 个实际运动分支",color=dark,fontsize=11)
    for ax in axes.flat:
        ax.spines[["top","right"]].set_visible(False)
        ax.spines[["left","bottom"]].set_color("#acb7be")
        ax.tick_params(colors=dark,labelsize=9)
        ax.set_axisbelow(True)
        ax.grid(axis="y",color="#e1e6e4",lw=.7)
    a,b,c,d = axes.flat
    def title(ax,name):
        ax.set_title(name,loc="left",pad=12,fontsize=13,color=dark)
    title(a,"A   同一动作库的装配结果")
    groups = [("A","no_frame"),("A","full"),("N","full"),("C","full")]
    bottom = np.zeros(4)
    for status,label,color in [("ok","成功",teal),("fail","执行失败",red),("exit","退出","#b7c3cd")]:
        counts = [sum(("fail" if r["result"] not in ("ok","exit") else r["result"])==status
                      for r in rows if (r["mode"],r["mask"])==key) for key in groups]
        bars = a.bar(range(4),counts,bottom=bottom,color=color,width=.62,label=label)
        a.bar_label(bars,labels=[str(v) if v>1 else "" for v in counts],label_type="center",
                    color=dark if status=="exit" else "white",fontsize=9)
        bottom += counts
    np.testing.assert_array_equal(bottom,[48]*4)
    a.set_xticks(range(4),["A 旧帧","A 新帧","N 新帧","C 新帧"])
    for j,count in enumerate(bottom):
        if count and sum(r["result"] not in ("ok","exit") for r in rows if (r["mode"],r["mask"])==groups[j])==1:
            a.text(j,count+1,"1",ha="center",color=red,fontsize=9)
    a.set_ylim(0,63)
    a.legend(ncol=3,loc="upper center",frameon=False,fontsize=9)
    title(b,"B   18 次退出对应的平面余量上界")
    excluded.sort(key=lambda r:float(r["continuous_upper"]))
    x = np.arange(1,19)
    b.scatter(x,[float(r["best"]) for r in excluded],s=24,c=blue,label="原库最大值")
    b.scatter(x,[r["continuous_upper"] for r in excluded],s=32,marker="^",c=red,label="连续放宽上界")
    b.axhline(.1,ls="--",color=dark,lw=1,label="要求 0.1 mm")
    b.set_xlabel("条件序号（按上界排序）")
    b.xaxis.set_major_locator(MaxNLocator(integer=True))
    b.set_ylabel("余量  /  mm")
    b.set_ylim(-1.53,.16)
    b.legend(loc="lower center",ncol=3,fontsize=8,frameon=False)
    title(c,"C   35 号起点、20 mm 柱的力曲线")
    title(d,"D   同一接触前缀下的中心高度")
    with np.load(S4/"p35_h20.npz") as f:
        start = f["prefix"][-1,0]
        for mode,mask,label,color in [("A","no_frame","A 旧帧",red),("A","full","A 新帧",teal)]:
            row, = [r for r in rows if r["parent"]=="35" and r["height"]=="20" and
                    r["mode"]==mode and r["mask"]==mask]
            raw = np.vstack((f["prefix"],f["a"+row["goal"]]))
            if sha256(raw.tobytes()).hexdigest()!=row["sha256"]:
                raise ValueError("trace")
            for ax,y in [(c,np.linalg.norm(raw[:,8:11],axis=1)),(d,raw[:,3])]:
                ax.plot(raw[:,0],y,lw=1.7,c=color,label=label)
                ax.scatter(raw[-1,0],y[-1],color=color,s=26,zorder=3)
    for ax in (c,d):
        ax.axvline(start,color=dark,ls=":",lw=1,label="分支")
        ax.set_xlabel("自仿真起点的时间  /  s")
        ax.set_xlim(0,3.25)
    c.legend(loc="upper left",frameon=False,fontsize=9)
    c.set_ylabel("合力  /  N")
    d.set_ylabel("高度  /  mm")
    fig.text(.08,.022,"实心圆为轨迹终点。旧帧分支在入口过载停止。合成新帧精度未经实测，本图仅用于解释开发观察。",color=dark,fontsize=10)
    fig.savefig(OUT/"comparison.png",dpi=165)
    fig.savefig(OUT/"comparison.pdf",metadata={"CreationDate":None})
    plt.close(fig)


if __name__=="__main__":
    font = font_manager.FontProperties(family=["Noto Sans CJK SC","Noto Sans CJK JP","WenQuanYi Micro Hei"])
    font_manager.findfont(font,fallback_to_default=False)
    plt.rcParams.update({"font.family":font.get_name(),"axes.unicode_minus":False,"pdf.fonttype":3})
    draw()
