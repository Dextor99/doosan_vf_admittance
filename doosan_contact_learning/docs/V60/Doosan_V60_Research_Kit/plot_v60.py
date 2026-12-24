"""Generate the schematic from analytic D-section data. Requires Noto Sans CJK JP."""
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import matplotlib.patches as patches
from matplotlib import font_manager
import sys
from pathlib import Path
from verify_v60 import np,N,D,P,A,C,L,S,G,T,cues
font='Noto Sans CJK JP'
font_manager.findfont(font,fallback_to_default=False)
blue='#3165c6'
navy='#112e48'
green='#007866'
red='#bb4626'
grey='#476580'
plt.rcParams.update({'font.family':font,'text.color':navy,'axes.labelcolor':navy,
    'axes.unicode_minus':False,'xtick.color':grey,'ytick.color':grey,'font.size':11})
fig=plt.figure(figsize=(13,8.9),facecolor='white')
fig.text(.04,.938,'同一工件，何时需要更多观测？',fontsize=23,weight='bold')
fig.text(.04,.89,'D 形理想截面   /   25 个顶点，各边法向间隙 2 mm   /   下方两条轴均为合成投影，成本为无量纲代理值',color=grey,fontsize=12)
def style(ax):
    ax.spines[['right','top']].set_visible(False)
    for s in ax.spines.values():
        s.set_edgecolor('#b1c3d5')
    ax.grid(color='#dde6ed',lw=.75)
    ax.set_axisbelow(True)
a=fig.add_axes([.089,.516,.375,.279])
style(a)
fig.text(.04,.83,'A    偏航在 ±6° 内，一次平移可兼顾',fontsize=14,weight='bold')
x=np.linspace(0,2.2,600)
y=np.minimum(x-A,L-C*x)
a.fill_between(x,0,y,where=y>=0,color='#dcf5ef')
a.plot(x,y,c=green,lw=2.7)
a.axhline(0,c=grey,ls='--',lw=.9)
a.plot([S,S],[0,G],':',c=green)
a.scatter([0,S,2],[-A,G,L-2*C],c=[red,green,red],zorder=4)
a.set(xlim=(-.05,2.22),ylim=(-.34,1.11),xlabel='沿负 x 方向的平移量 (mm)',ylabel='最坏几何裕量 (mm)')
a.text(S,.92,'1.052 mm，裕量 0.857 mm',ha='center',c=green,weight='bold')
a.text(.1,-.23,'居中',c=red)
a.text(1.99,-.246,'过度平移',c=red,ha='right')
a.text(1.02,.23,'可容纳',ha='center',color=green)
fig.text(.54,.83,'B    固定偏航 0°，任意两种可兼顾，三种无解',fontsize=14,weight='bold')
b=fig.add_axes([.56,.516,.394,.279])
style(b)
base=np.array([np.linalg.solve(N[[i-1,i]],[2,2]) for i in range(len(N))])
for t,c,name in zip(T,[blue,red,green],'ABC'):
    b.add_patch(patches.Polygon(base-t,fc=c,alpha=.12))
    b.add_patch(patches.Polygon(base-t,fc='none',ec=c,lw=1.8))
    b.text(*-t,name,c=c,weight='bold',fontsize=15,ha='center',va='center')
b.set(xlim=(-4.7,4.0),ylim=(-4.2,4.2),xlabel='平移分量 u (x)  /  mm',ylabel='平移分量 u (y)  /  mm')
b.set_aspect('equal',adjustable='datalim')
for i,j,l in [(0,1,'AB'),(0,2,'AC'),(1,2,'BC')]:
    b.text(*(-(T[i]+T[j])/2),l,fontsize=8,ha='center',va='center',weight='bold')
fig.text(.04,.381,'C    预算改变了两条观测轴的互补关系',fontsize=14,weight='bold')
res=cues()
v,m=res['V_cut'],res['M_cut']
for i,(title,mode) in enumerate(zip(['1.20    两条都需足够精确','1.30    第一条必须足够精确','1.32    任一条足够精确即可'],['and','v','or'])):
    a=fig.add_axes([.082+.316*i,.122,.243,.18])
    style(a)
    a.set_facecolor('#fae8e0')
    for x1,y1,x2,y2 in [(0,0,v,m)]+([(0,m,v,3)] if i>=1 else [])+([(v,0,3,m)] if i==2 else []):
        a.add_patch(patches.Rectangle((x1,y1),x2-x1,y2-y1,fc='#cbebe4',ec='none'))
    a.axvline(v,ls='--',color=grey,lw=.9)
    a.axhline(m,ls='--',color=grey,lw=.9)
    a.set(xlim=(0,3),ylim=(0,3),xlabel='第一轴误差半径',xticks=[0,v,3],xticklabels=['0','1.692','3'],yticks=[0,m,3],yticklabels=['0','1.562','3'])
    if not i: a.set_ylabel('第二轴误差半径')
    a.set_title(title,fontsize=12,weight='bold',pad=9)
    a.text(.82,.68,'可行',color=green,ha='center',weight='bold')
    a.text(2.34,2.2,'冲突',color=red,ha='center',weight='bold')
fig.text(.04,.026,'图 B 的每个轮廓表示一个状态的可行平移集合。图 C 的判定在精度临界处采用严格小于，绘图标注已舍入。以上均为静态算例。',color=grey,fontsize=10.5)
path=Path(sys.argv[1])
if path.exists(): raise SystemExit('Choose another path')
fig.savefig(path,dpi=180)
