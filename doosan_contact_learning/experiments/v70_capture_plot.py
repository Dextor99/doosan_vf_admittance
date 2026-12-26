"""Plot both A1 outcomes without pooling selected cohorts."""
import matplotlib
matplotlib.use("Agg")
from matplotlib import pyplot as plt
from matplotlib import font_manager
import numpy as np
from .v70_capture import OUT,read


def draw():
    rows = read(OUT/"summary.csv")
    font = font_manager.FontProperties(family=["Noto Sans CJK SC","Noto Sans CJK JP","WenQuanYi Micro Hei"])
    plt.rcParams.update({"font.family":font.get_name(),"axes.unicode_minus":False})
    fig,axes = plt.subplots(2,2,figsize=(11,7))
    fig.subplots_adjust(left=.12,right=.97,top=.80,bottom=.12,wspace=.27,hspace=.46)
    fig.patch.set_facecolor("#fafbf9")
    fig.text(.05,.925,"A1    横向刚度、摩擦与倒角对两项结果的影响",fontsize=18,weight="bold",color="#153752")
    fig.text(.05,.865,"每格为通过数    /    接触时间常数 3 ms    /    同一列各刚度共用探触前缀",fontsize=11)
    for i,(group,label,n) in enumerate([("timeout","原超时组",18),("rim","原外壁余量不足组",23)]):
        for j,(metric,title) in enumerate([("seated","稳定落座"),("precise","精密合格")]):
            ax = axes[i,j]
            cells = np.zeros((6,3))
            names = []
            for y,(mu,k) in enumerate((mu,k) for mu in (.05,.18,.30) for k in (4,1)):
                names.append(f"{mu:.2f}   /   {k}")
                for b in range(3):
                    val, = [r for r in rows if r["group"]==group and int(r["tau"])==3 and
                            int(r["bevel"])==b and float(r["mu"])==mu and int(r["kp"])==k]
                    cells[y,b] = int(val[metric])
            ax.imshow(cells,cmap="GnBu",vmin=0,vmax=n,aspect="auto")
            for (y,x),v in np.ndenumerate(cells):
                ax.text(x,y,str(int(v)),ha="center",va="center",color="white" if v>n*.6 else "#152d40")
            ax.set_xticks(range(3),["0 mm","1 mm","2 mm"])
            ax.set_yticks(range(6),names)
            ax.set_title(f"{label}   ·   {title}   (n={n})",loc="left",pad=9)
            for spine in ax.spines.values():
                spine.set_visible(False)
            for line in (1.5,3.5):
                ax.axhline(line,color="white",lw=2)
    fig.text(.05,.035,"横轴为倒角宽度。纵轴为摩擦系数 / 横向刚度 (N/mm)。两组的释放条件不同，仅在组内比较。",fontsize=10)
    fig.savefig(OUT/"capture.png",dpi=155)
    plt.close(fig)


if __name__=="__main__":
    draw()
