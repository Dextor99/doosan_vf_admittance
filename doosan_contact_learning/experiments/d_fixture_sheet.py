"""Drawing of nominal geometry, not a released manufacturing print."""
import sys
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Circle,Rectangle,Polygon
from .d_fixture import VERSION,P,CFG,H,C,R,Z,G,LIP,offset,BORE


def draw(folder):
    folder.mkdir(parents=True, exist_ok=False)
    plt.rcParams.update({'font.family':'Noto Sans CJK JP','axes.unicode_minus':False,
                        'pdf.fonttype':3})
    ink='#183247'
    teal='#16776f'
    blue='#9dcae9'
    orange='#ef9c3a'
    fig=plt.figure(figsize=(13,8),facecolor='white')
    def axis(rect,lim):
        a=fig.add_axes(rect)
        a.set_aspect('equal')
        a.set_xlim(*lim[:2])
        a.set_ylim(*lim[2:])
        a.axis('off')
        return a
    def rect(a,x,y,w,h,color):
        a.add_patch(Rectangle((x,y),w,h,facecolor=color,edgecolor=ink,lw=1.1))
    def poly(a,pts,color):
        a.add_patch(Polygon(pts,facecolor=color,edgecolor=ink,lw=1.1))
    def circle(a,x,y,r,color):
        a.add_patch(Circle((x,y),r,facecolor=color,edgecolor=ink,lw=1))
    def dim(a,x,y,x2,y2,s):
        a.annotate('',xy=(x,y),xytext=(x2,y2),arrowprops=dict(arrowstyle='<->',lw=1,color=ink,shrinkA=0,shrinkB=0))
        a.text((x+x2)/2,(y+y2)/2,s,ha='center',va='center',fontsize=10,color=ink,
               bbox=dict(facecolor='white',edgecolor='none',pad=1),rotation=90 if x==x2 else 0)
    fig.text(.045,.93,'D 型工件装配夹具    /    可换导向柱',size=21,weight='bold',color=ink)
    fig.text(.95,.935,f'方案 V{VERSION}     ·     单位 mm     ·     设计评审用',ha='right',size=11,color=teal)
    fig.text(.045,.857,'01    俯视   |   就位状态',color=teal,size=13)
    ax=axis([.01,.115,.43,.71],(-96,96,-96,96))
    rect(ax,-70,-80,140,160,'#e4ebed')
    rect(ax,-55,-65,110,130,'#6bb5a9')
    poly(ax,offset(G+LIP),'#c2dfd9')
    poly(ax,offset(G),'white')
    poly(ax,P,blue)
    circle(ax,0,0,BORE,'white')
    circle(ax,0,0,R,orange)
    circle(ax,0,0,R-C,'#ffce88')
    for x,y in CFG['bolt_xy']:
        circle(ax,x,y,5.25,'white')
        circle(ax,x,y,2.75,ink)
    circle(ax,0,-56,3,'white')
    ax.plot([0,0],[55,57],lw=11,color='white',solid_capstyle='round')
    ax.plot([-64,64],[0,0],lw=.7,ls='-.',color=ink)
    ax.plot([0,0],[-49,49],lw=.7,ls='-.',color=ink)
    for x in [-63,63]:
        ax.text(x,3,'A',ha='center',color=ink)
    dim(ax,-70,-87,70,-87,'140')
    dim(ax,-77,-80,-77,80,'160')
    w,b=31+G,43+G
    dim(ax,45,-b,45,b,str(2*b))
    dim(ax,-w,73,w,73,str(2*w))
    fig.text(.46,.857,'02    A–A 剖面   |   过孔轴，省略紧固与定位细节',color=teal,size=13)
    side=axis([.445,.44,.52,.41],(-84,84,-28,53))
    rect(side,-70,-16,140,16,'#e4ebed')
    for s in [-1,1]:
        poly(side,[(s*x,y) for x,y in [(w,0),(55,0),(55,20),(w+LIP,20),(w,20-LIP)]],'#6bb5a9')
        rect(side,25 if s==1 else -31,0,6,40,blue)
    poly(side,[(-R,0),(R,0),(R,H-C),(R-C,H),(C-R,H),(-R,H-C)],orange)
    side.plot([0,0],[-15,45],lw=.7,ls='-.',color=ink)
    dim(side,-R,12,R,12,f'Ø{2*R:g}')
    dim(side,-25,46,25,46,'Ø50')
    for x,h in [(-63,40),(-46,30),(65,20)]:
        side.plot([x,0 if h==30 else (-31 if h==40 else 55)],[h,h],ls=':',lw=.9,color=ink)
        dim(side,x,0,x,h,str(h))
    for xy,dest,label in [((R-C/2,H-C/2),(40,38),'C2 × 45°'),((w+LIP/2,20-LIP/2),(46,27),'C1 × 45°')]:
        side.annotate(label,xy=xy,xytext=dest,color=ink,fontsize=10,arrowprops=dict(arrowstyle='->',color=ink))
    side.text(0,-9,'底板厚 16',ha='center',va='center',color=ink)
    fig.text(.46,.425,'03    柱高对照   |   从槽底量起，虚线为槽口',size=13,color=teal)
    for i,h in enumerate([20,30,40]):
        a=axis([.455+i*.168,.195,.158,.205],(-40,40,-9,49))
        rect(a,-38,-6,76,6,'#e4ebed')
        for x in [-38,w]:
            rect(a,x,0,38-w,20,'#6bb5a9')
        poly(a,[(-R,0),(R,0),(R,h-C),(R-C,h),(C-R,h),(-R,h-C)],orange)
        a.axhline(20,color=ink,lw=1,ls='--')
        a.text(0,9,f'H{h}',ha='center',color=ink,weight='bold')
        fig.text(.535+i*.168,.173,['齐平对照','主方案 · 高出 10','长柱对照 · 高出 20'][i],
                 ha='center',color=ink,fontsize=10)
    for x,c,s in [(.055,blue,'工件'),(.15,'#6bb5a9','槽框'),(.245,orange,'中心柱')]:
        fig.patches.append(Rectangle((x,.093),.015,.019,transform=fig.transFigure,facecolor=c))
        fig.text(x+.021,.092,s,fontsize=10,color=ink)
    fig.text(.46,.09,f'内外侧名义单边间隙均为 {G}。夹爪包络、机台接口、公差与刀具圆角待核实。',size=10,color=ink)
    fig.savefig(folder/'fixture.png',dpi=160)
    fig.savefig(folder/'fixture.pdf')
    plt.close(fig)


if __name__=='__main__':
    draw(Path(sys.argv[1]))
