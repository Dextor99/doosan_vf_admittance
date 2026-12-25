"""Descriptive FastTrack outputs. Does not modify the frozen routing rule."""
from collections import Counter, defaultdict
import csv
import json
from pathlib import Path
from statistics import mean
import sys
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

plt.rcParams.update({'font.family':'Noto Sans CJK JP','axes.unicode_minus':False,
                     'axes.spines.top':False,'axes.spines.right':False})
METHODS = dict(A='高位比例 A',B='原 B5',C='几何选路 C',direct='直接继续',probe='固定试探比例')


def read(path):
    with path.open() as f:
        return list(csv.DictReader(f))


def save(path,rows):
    with path.open('x',newline='') as f:
        writer = csv.DictWriter(f,fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def metrics(rows):
    def avg(k):
        return mean(float(r[k]) for r in rows)
    return dict(n=len(rows),passed=sum(r['reason']=='ok' for r in rows),
                mean_ms=avg('elapsed_ms'),mean_peak_n=avg('peak_n'),mean_peak_nm=avg('peak_nm'),
                mean_impulse_ns=avg('impulse_ns'),images=sum(int(r['sample'])>0 for r in rows),
                probes=sum(r['A']=='probe' for r in rows))


def report(root,out):
    rows = read(root/'analysis/methods.csv')
    pairs = read(root/'analysis/pairs.csv')
    if len(rows)!=5440 or len(pairs)!=2176:
        raise ValueError('missing method or pair')
    out.mkdir(parents=True,exist_ok=False)
    stats,comparisons = [],[]
    for split in ['main','3600','3800','4200','5000']:
        for k in METHODS:
            group = [r for r in rows if r['method']==k and
                     (r['budget_ms']!='5000' if split=='main' else r['budget_ms']==split)]
            stats.append(dict(split=split,method=k,**metrics(group)))
        for k in ('A','B'):
            g = [r for r in pairs if r['reference']==k and
                 (r['budget']!='5000' if split=='main' else r['budget']==split)]
            shared = [r for r in g if int(r['both_ok'])]
            comparisons.append(dict(split=split,reference=k,n=len(g),
                changed=sum(int(r['different']) for r in g),
                rescued=sum(r['candidate_ok']>r['reference_ok'] for r in g),
                lost=sum(r['candidate_ok']<r['reference_ok'] for r in g),
                mean_diff_ms=mean(int(r['time_diff']) for r in g),both_ok=len(shared),
                both_ok_diff_ms=mean(int(r['time_diff']) for r in shared) if shared else None))
    save(out/'results.csv',stats)
    save(out/'paired.csv',comparisons)
    main = [r for r in rows if r['budget_ms']!='5000']
    groups = defaultdict(list)
    for r in main:
        groups[r['method'],r['family'],r['layer'],r['revisit_latency_ms']].append(r)
    save(out/'strata.csv',[dict(method=k,family=f,layer=l,delay=t,**metrics(g))
                            for (k,f,l,t),g in sorted(groups.items())])
    reasons = Counter((r['method'],r['reason']) for r in main)
    save(out/'causes.csv',[dict(method=k,reason=v,count=n) for (k,v),n in sorted(reasons.items())])
    latency = np.array([float(r['route_ms']) for r in rows if r['method']=='C'])
    runs = [json.loads(p.read_text()) for p in sorted(root.glob('S1_*.json'))]
    costs = [v['cpu_wall_ms'] for run in runs for seq in run['events'] for v in seq]
    decision = dict(C_choices=Counter(r['decision'] for r in main if r['method']=='C'),
                    C_wall_ms=np.percentile(latency,[50,95,99,100]).tolist(),
                    C_overrun=int(sum(latency>5)),sim_events=len(costs),
                    sim_overrun=sum(v>5 for v in costs))
    (out/'timing.json').write_text(json.dumps(decision,indent=2)+'\n')
    fig,ax = plt.subplots(figsize=(8.3,4.5),layout='constrained')
    t = np.linspace(0,300,301)
    line = 805/(1085+t)*100
    ax.fill_between(t,line,100,color='#def4ec')
    ax.plot(t,line,color='#126657',lw=2.5)
    ax.text(130,86,'两路均通过时，试探更快',ha='center',color='#126657')
    ax.text(143,42,'固定高位复看更快',ha='center',color='#384e65')
    for x in (60,240):
        y = line[x]
        ax.scatter([x],[y],c='#c45526',zorder=3)
        ax.annotate(f'{x} ms · {y:.1f}%',(x,y),xytext=(-32,10),textcoords='offset points')
    ax.set(xlim=(0,300),ylim=(30,100),xlabel='二次视觉延迟（ms）',ylabel='试探后免复看概率（%）')
    ax.set_title('固定时长模型的节拍边界   |   完整试探预算 ≥ 3645 ms + 延迟',loc='left',pad=12)
    fig.savefig(out/'boundary.png',dpi=165)
    plt.close(fig)
    fig,ax = plt.subplots(figsize=(8.4,4.6),layout='constrained')
    base = np.zeros(len(METHODS))
    labels = dict(load='载荷停止',timeout='超时',geometry='轮廓越界',unstable='不稳定',
                  unseated='未就位',unreleased='未释放',exit='退出')
    for i,v in enumerate(sorted({v for _,v in reasons if v!='ok'})):
        widths = [reasons[k,v] for k in METHODS]
        ax.barh(list(METHODS.values()),widths,left=base,label=labels.get(v,v),
                color=['#20786f','#cf653b','#627fa4','#aa8750','#924565','#76aeb9'][i%6])
        base += widths
    for i,n in enumerate(base):
        ax.text(n+3,i,str(int(n)),va='center')
    ax.set_xlim(0,max(base)*1.18+10)
    ax.invert_yaxis()
    ax.legend(loc='lower right',bbox_to_anchor=(1,1),frameon=False,ncol=3)
    ax.set_xlabel('未通过条件数（每法 816 条，136 个开发起点）')
    ax.set_title('按首个终止原因分解',loc='left',pad=14)
    fig.savefig(out/'failures.png',dpi=165)
    plt.close(fig)


if __name__=='__main__':
    report(Path(sys.argv[1]),Path(sys.argv[2]))
