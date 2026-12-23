"""Plots use the archived development data only."""
from pathlib import Path
import numpy as np


def plots(out, families, frames, read):
    from matplotlib import use
    use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib import font_manager
    from .review_v53 import ZERO, ROLES, branch

    font = Path("/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc")
    if font.exists():
        font_manager.fontManager.addfont(font)
        plt.rcParams["font.family"] = font_manager.FontProperties(fname=font).get_name()
    plt.rcParams.update({"axes.spines.top":False,"axes.spines.right":False,
                         "axes.spines.left":False,"axes.edgecolor":"#b3c0cc",
                         "axes.unicode_minus":False,"text.color":"#173952"})
    teal,blue,red = "#008579","#224c77","#c04d20"

    def finish(fig, name):
        fig.savefig(out/(name+".png"),dpi=155,bbox_inches="tight")
        plt.close(fig)

    fig, axes = plt.subplots(3,1,figsize=(10,8),layout="constrained")
    for ax,key,title in zip(axes,("visible_mm","velocity_mm_s","tracking_mm"),
                            ("可见插深 / mm","反馈轴向速度 / (mm/s)","反馈位置 − 上次实发目标 / mm")):
        for i,rows in enumerate([[f for f in families if f["role"]==r] for r in ROLES]+[frames]):
            for contact, color, y in [(0,blue,-.12),(1,teal,.12)]:
                x = [r[key] for r in rows if r["contact"]==contact]
                ax.scatter(x,[i+y]*len(x),s=12,color=color,alpha=.55,
                           label=("接触" if contact else "无接触") if not i else None)
        x = [r[key] for r in frames if r["empty"]]
        ax.scatter(x,[4]*len(x),marker="x",color=red,s=35,label="空集末帧")
        ax.set_yticks(range(5),["拟合","残差校准","验证","诊断","延长 B2"])
        ax.set_ylim(4.6,-.6)
        ax.set_title(title,loc="left",fontsize=12)
        ax.grid(axis="x",alpha=.2)
    axes[0].axvspan(.85,1.15,color="#eab64d",alpha=.25,label="模式重叠区")
    axes[0].set_xlim(-.85,5.1)
    axes[0].axvline(5,ls=":",color=blue)
    axes[0].legend(loc="upper right",frameon=False,ncol=2,fontsize=9)
    fig.suptitle("插销决策前的状态分布   |   294 个归档家族与 555 个开发决定",fontsize=15)
    finish(fig,"coverage")

    fig, axes = plt.subplots(3,2,figsize=(11,7),layout="constrained",sharex="col")
    for col,(group,title) in enumerate([("mouth_dev_401004","401004 · 空集"),("mouth_dev_401007","401007 · 到时")]):
        raw = np.load(read(group+".npy")).reshape(-1,branch.STEPS+1,len(branch.COLUMNS))
        post = np.vstack([*raw[:,:-1],raw[-1,-1:]])
        pre = np.load(read(group+"/trace.npy"))[:branch.START]
        pos = np.vstack([pre[:,1:4],post[:,4:7]])*1000
        cmd = np.vstack([pre[:,4:7],post[:,7:10]])*1000
        t = np.arange(len(pos))*branch.DT-.3
        nominal = np.minimum(1,(t+.3)/.2)
        path = cmd[0]+(pre[-1,4:7]*1000-cmd[0])*(nominal**2*(3-2*nominal))[:,None]
        for axis,signal,label in zip(axes[:,col],(lambda a:ZERO*1000-a[:,2],
                                      lambda a:np.hypot(a[:,0],a[:,1]),lambda a:a[:,2]-pos[:,2]),
                                      ("轴向插深 / mm","横向偏心 / mm","轴向位置减目标 / mm")):
            axis.plot(t,signal(cmd),color=blue,lw=1.4,label="累计实发")
            axis.plot(t,signal(path),color=red,lw=1.4,ls="--",label="原路径")
            if axis!=axes[2,col]:
                axis.plot(t,signal(pos),color=teal,lw=1.8,label="实际")
            axis.axvspan(0,.4,color="#eab64d",alpha=.2)
            axis.grid(alpha=.18)
            if col==0:
                axis.set_ylabel(label)
        axes[0,col].set_title(title)
        axes[2,col].set_xlabel("相对分叉时间 / s")
    axes[0,0].legend(frameon=True,fontsize=9,loc="lower right",ncol=3)
    fig.suptitle("固定横向参考与轴向换向   |   浅黄色为 T40 原决定窗口",fontsize=15)
    finish(fig,"tracking")
