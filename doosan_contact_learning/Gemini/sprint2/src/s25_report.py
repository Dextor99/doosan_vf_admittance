"""Render the review tables from the public numeric archive."""
from pathlib import Path
import json
import numpy as np

OUT=Path(__file__).resolve().parents[1]/"results/B3/s25_prefab_audit"


def fmt(x,n=3):
    return "—" if x is None else f"{x:.{n}f}"


def join(values,n=3):
    return " / ".join(fmt(x,n) for x in values)


def stats(r):
    return "—" if not r else join(r[k] for k in ("P95","Max","RMS"))


def interval(values):
    return "–".join(fmt(x) for x in values)


def tiers(s):
    return "–".join("T"+str(i) for i in sorted(set(s["tier_bounds"])))


def route(slot):
    r=slot["nominal"]
    return f"{r['phi']:.3f} T{r['tier']}"


def render(data):
    text=[]
    p=text.append
    def head(labels):
        p("\n| "+labels+" |")
        p("|"+"---|"*(labels.count("|")+1))
    def row(*values):
        p("| "+" | ".join(map(str,values))+" |")
    v=data["variants"]
    best=data["best_paired_yaw"]
    design=data["design"]
    ref=v["C0"]
    cand=v[best]
    p("# S2.5-3　加工前离线复核")
    p(f"""
基线 d43a905。**保留冻结 v2.1。** 在四组共同通过的主网格帧上，{best} 的偏航 RMS 在候选中最低，
从 {ref['common']['errors']['dyaw_deg']['RMS']:.3f}° 降至 {cand['common']['errors']['dyaw_deg']['RMS']:.3f}°。
仅外轮廓精配准 C1 的主网格单帧偏航 P95 从 1.729° 降至 0.344°，切换点从 23 降至 1（P22 极差 1.002°）。
同时 XY P95 从 0.343 升至 0.557 mm，整轮多拒 24 帧，E01、E06 被拒。C2 的 n≥7 仍覆盖 25 点，但 B01 被拒且单帧最大偏航增至 2.311°。C3 未消除切换。
候选只用于敏感性对照，未替换生产参数。
所有实拍统计仅表示相对一致性。同一批数据用于诊断和比较，无独立新样本，不能作绝对精度或泛化保证。

## A　偏航跳变

只读校验完整会话校准、锁和 280 对图像与深度哈希。用原始法兰反馈与冻结手眼转换到基座。
C0 每帧直接调用冻结 register，并与通用实现逐帧核对。302 帧位姿、门控、各分区指标完全相等，最大分区差 0。
280 帧接收状态与归档相同，有效帧残差逐轴差小于 1e-9。没有用留出帧或机器人真值拟合参数。

四组共用深度、ROI、360° 粗搜、四起点、Powell 与 Nelder-Mead。C1 仅在精配准屏蔽孔。
C2 用灰度高斯导数沿投影法向的绝对对比度，双线性插值后用 tanh 饱和。两阶段 σ=τ/3，τ 为 10、4 px，亮度尺度 255/3。
C3 叠加两项。候选均用自身目标比较非邻域对手，保持 20° / 5% 规则与原 Canny 毫米验收。
孔在理想旋转下不提供方向信息，但实际孔采样和遮挡会影响平移。

### 固定深度换 RGB，及反向对照

每点取冻结有效偏航残差最小、最大帧 A/B（从 0 编号），只作事后极端案例。
前两列为深度固定在 A、B 时 RGB 从 A 换到 B 的平面偏航变化，后两列固定 RGB 换深度，单位 °。""")
    head("点与帧 A/B | 固深 A | 固深 B | 固色 A | 固色 B")
    for k,r in data["swap"].items():
        row(k+" "+"/".join(map(str,r["indices"])),*[fmt(x) for x in r["rgb_delta"]+r["depth_delta"]])
    p("""
P11 换色可稳定触发约 1.95° 跳变，换深度不超过 0.020°。P01、P24 换色或换深度均可能跳变，
依赖另一输入。深度改变平面、质心与优化起点，不能将全部跳变归于单一输入。

![固定 XY 能量](figures/yaw_landscape_p01.png)

下表固定各帧最优 XY，扫描拟合偏航 ±3°，间隔 0.05°。单元为最低与次低内点局部谷相对角度及代价差。
不计端点。表中按代价排序，细小锯齿也会入列。缺少次谷用 —。图中另外要求两谷相隔至少 1°，以显示不同谷底，均不参与放行。
P01 帧 9 的全轮廓与外轮廓在约 +1.85° 仍有竞争谷，去掉孔后没有消失。改权重同时改变 XY 与优化路径，不能认定孔是唯一成因。""")
    head("点 / 帧 | 全轮廓 | 外轮廓 | 切角")
    def valley(q):
        return join(q["offsets_deg"][:2],2)+" Δ"+fmt(q["delta"],5)
    for x in ref["frames"]:
        if x["point"] in data["swap"] and x["frame"] in data["swap"][x["point"]]["indices"]:
            row(f"{x['point']} / {x['frame']}",*[valley(x["profiles"][k]) for k in ("all","outer","chamfer")])
    p("\n### 回归和相对误差\n")
    head("版本 | 历史12 | B01 | E组10 | 22帧拒绝项 | 大错位放行 | 全部有效 / 280 | 拒绝率 | 崩溃 | 局部次谷 / 280")
    for k,m in v.items():
        h=m["history"]
        rejected=[pt for pt,z in h.items() if z["reasons"]]
        a=m["all_frames"]
        row(k,12-sum(not pt.startswith("E") for pt in rejected),"通过" if "B01" not in rejected else "拒绝",
            10-sum(pt.startswith("E") for pt in rejected),"、".join(rejected),
            sum(z["gross_accepted"] for z in h.values()),a["accepted"],f"{a['rejection_rate']:.2%}",a["failed"],m["secondary_count"])
    p("""
历史静默大错位筛查用相对原版诊断位姿差 >3 mm 或 >5° 且被放行。逐图核对 22 帧放行轮廓、内孔与切角，未见明显错位或翻转。没有独立绝对真值，不能证明零误接受。
门控拒绝与异常分开计数。逐帧原因、各点有效数及次谷记录见 [JSON](s25_prefab_audit.json)。

直接用 b33_analysis.summarize，以各版主网格有效单帧的分量中值与环绕偏航中值为参考。
单帧分母 250，完整十帧与 n≥7 分母 25。固定17为原版完整组交集，候选仍须十帧全通过。
均值用圆周均值，中值先环绕。斜率为 TCP 与相机 X/Y 对 dx、dy、XY 范数绝对斜率的最大值，单位 mm/mm。""")
    head("版本 | 口径 | 有效 | XY P95 / Max / RMS mm | 偏航 P95 / Max / RMS ° | 最大斜率")
    for k,m in v.items():
        for name in ("single","mean10","median10","mean10_fixed17","median10_fixed17","mean10_n7","median10_n7"):
            r=m[name]
            row(k,name,r["accepted"],stats(r["errors"]["xy_mm"]),stats(r["errors"]["dyaw_deg"]),fmt(r["max_slope"],4))
    p("""
同点有效偏航解环后极差 >1° 记为明显切换代理，至少两帧。该指标不等于双峰显著性检验。
对照列仅用四版共同放行的主网格帧，重新居中。首末漂移给出完整十帧均值，缺组则另列实际有效帧均值。""")
    head("版 | 点数 | 极差中位 / 最大 ° | 切换点 | 共同帧数 | 共同 XY RMS / 偏航 RMS | 共同切换点 | 中心有效 C0/1/2 | 首末 XY mm / 偏航 °")
    for k,m in v.items():
        q=m["within_yaw"]
        c=m["common"]
        e=c["errors"]
        z=m["center_sensitivity"]
        delta=z.get("delta")
        row(k,len(q["spans"]),join([q["median"],q["maximum"]]),q["switches"],e["xy_mm"]["n"],
            join(e[key]["RMS"] for key in ("xy_mm","dyaw_deg")),c["switches"],
            "/".join(str(z["C"+str(i)]) for i in range(3)),
            ("完整 " if z["C0"]==z["C2"]==10 else "仅敏感性 ")+
            (join([delta["xy_mm"],delta["dyaw_deg"]]) if delta else "—"))
    p("""
![偏航逐帧对照](figures/yaw_ablation_compare.png)

## B　R84 无孔五边形

**仅合成验证。** 用 3_self_all30 畸变投影，顶面距 282 mm，84 × 50.4 × 40 mm，右上 14 × 14 切角。
固定种子 2503+i，平移随机 ±30 mm，投影抗锯齿、模糊和偏移阴影，亮度噪声 σ=4，深度噪声 σ=0.55 mm，
随机清空 10% 顶面深度。按有序采样和实际边方向分区，任何非轴对齐边计入切角，缺孔时不扣孔面积、不做孔门控。
无孔时两组目标分别完全重合，表中每行包含 12 个位姿。""")
    head("等价版本 | 放行 | 异常 | 误翻 | XY P95 / Max mm | 偏航绝对 P95 / Max ° | 最小对手差")
    for k,rows in data["synthetic"].items():
        row("C0 / C1" if k=="C0" else "C2 / C3",sum(not r["reasons"] for r in rows),0,
            sum(abs(r["yaw"])>90 for r in rows),
            *[join(np.percentile([abs(r[x]) for r in rows],[95,100])) for x in ("xy","yaw")],
            fmt(min(r["gap"] for r in rows)))
    p("""
![R84 合成叠画](figures/r84_synthetic_overlay.png)

## C　两批工装的条件复算

只读调用 B3.4 适配器和冻结 Sprint 1 PG-3T。保留 8 mm 行程、16 边形捕获扩张、20 mm 啮合、引理 1 倾角损失及原策略附加余量。
下列偏航与平移均为边际量。RSS 与 linear 分别将 23 训 / 7 留出 RMS (0.521375 mm, 0.164354°) 按平方和开方、同向相加。
留出值含随机误差，不能识别固定偏置。R84 暂借 D 实拍预算，不使用合成误差。

### 表 1　紧槽与临界入口

单边净间隙 c=0.40，45° 倒角水平投影 w=0.50，入口 d=c+w。每格为名义 Φ、分档和 Φ=0.5 的 d* (mm)。
用原居中漏斗积分求根，角步长 ≤0.125°，临界尺寸按数值估计。Φ 是理想覆盖指数，不是入槽成功率。""")
    head("版本 | 预算 | mm / ° | D Φ 档 / d* | R84 Φ 档 / d*")
    for r in design["link"]:
        row(r["version"],r["key"],join(r["budget"]),*[route(r[n]["tight"])+" / "+fmt(r[n]["critical"]) for n in ("D","R84")])
    p("""
### 表 2　D4 倒角消融与 D5 临界候选

c=0.40。D4 固定 w=2.00。D5 每行以 w*=d*−0.40 取至 0.001 mm，不代表多种已定型尺寸。
若 w<0.15 则无法承受给定双向公差。各槽每格为 w、最坏至最好 LP 余量 g (mm)、Φ 区间及档位。
净间隙和倒角各独立 ±0.15，故入口 ±0.30。另控入口 ±0.15 的区间另见 JSON 的 mouth_control。
紧槽和临界槽不应混用。临界槽用于观察切换，跨档是预期现象。""")
    head("版本 | 预算 | D4 w / g / Φ / 档 | D5 w / g / Φ / 档")
    def desc(slot):
        if not slot["feasible"]:
            return fmt(slot["w"])+" 不可行"
        q=slot["independent"]
        return " / ".join([fmt(slot["w"]),interval(q["margin_bounds_mm"]),interval(q["phi_bounds"]),tiers(q)])
    for r in design["link"]:
        row(r["version"],r["key"],desc(r["D"]["D4"]),desc(r["D"]["D5"]))
    p("\n**单帧 Max 线性叠加下的加工差异**")
    for r in design["link"]:
        if r["key"]=="single_Max_linear":
            q=r["D"]
            p(f"\n- {r['version']} 的 D 紧槽名义 {route(q['tight'])}，仅控 c、w 时 {tiers(q['tight']['independent'])}，再控入口时 {tiers(q['tight']['mouth_control'])}。"
              f"D4 为 {tiers(q['D4']['independent'])}，D5 的临界 w 约 {q['critical']-.4:.3f} mm。")
    p("""
在上述预算下，D 紧槽另控入口后 Φ 上限分别为 0.360、0.481。R84 仅控 c、w 时，借用 C0 预算的 Φ 上限为 0.472，
借用 C1 预算则为 0.650，会跨档。R84 本身无孔，C1 与 C0 等价。这项差异仅来自对 D 件误差的借用。
如需保留 R84 多触档，第一批后复测其自身误差并评估另控入口。D5 仅作临界试验，不能保证固定档位。

### 表 3　第二批 R84 宽槽

仍按冻结单帧 Max 线性情景 1.1261 mm / 1.9899°。直壁按 c−0.15，倒角名义 2.00。
在构建刚体域前另扣 abs(z₀) sin ε，ε≈0.7071°。各格为 r_cap=0 / 0.5 mm 的 g_min，单位 mm。""")
    head("偏移 mm | c=3.0 | c=3.2 | c=3.5 | c=4.0")
    for z in (0,5,10,15,20,30):
        row(z,*[join([r["rigid"]["g_min"],r["nominal"]["g_min"]]) for r in design["wide"] if r["z"]==z])
    p("""
在偏移不超过 30 mm 的假设下，建议第二批宽槽优先 c=3.5 mm，直壁 91.0 × 57.4 mm。
这是扫描中完全不借助捕获扩张仍全程有正余量的最小档。若还有额外未建模偏差，需先核算剩余裕量再考虑 4.0。

### 表 4　90° CNC 内角圆角上限

各格为名义 / 净间隙下限下的最大槽内圆角，单位 mm。用 R_slot ≤ R_part + c/(1−1/√2)。
这是匹配外圆角与直角壁的平面限制，非切角或三维刀具干涉证明。未实测外圆角时按 0。
加工限值应向下取整并另留刀具和测量余量。D3、D4、D5 共用 c=0.40。""")
    head("工件 | c | R_part=0 | R_part=0.5 | R_part=1.0")
    rows=design["radii"]
    for i in range(0,len(rows),3):
        row(rows[i]["part"],fmt(rows[i]["c"],2),*[join([r["nominal"],r["low"]],4) for r in rows[i:i+3]])
    p("""
**图纸提示。** c=0.40 的 D 与 R84 若工件外角按尖角，配对下限 c=0.25 给出 R_slot≤0.853553 mm。
按百分位向下取 R0.85，若采用无清角的常规立铣刀，刀径按不超过 1.70 mm 初筛。须另核实 20 mm 深度的刀具可达性与刚度。

## 停点与复核

本次只用于两批加工设计与风险排查。第一批应实测轮廓、切角、刀具残料和配对净间隙。
沿用冻结 D 紧槽时，仍须在各壁法向另控入口 0.90±0.15 mm。第二批正式紧槽与临界槽必须等第一批首件到货，
完成 B4、B5、B3.4a 和 B6 的基准、偏置、接触及捕获半径核验再定型。未改手册，无硬件操作。
停在 S2.5-3 等待 Gemini 裁决。

复跑需本机原始会话。PY10 单线程数值库下，依次用 python -B 运行 src 中的 s25_yaw_ablation.py 和 s25_publish.py。
前者写相对量中间文件 replay.tmp，后者出图、JSON 和本报告。临时文件不归档。[离线测试](tests.log)。
""")
    (OUT/"REPORT.md").write_bytes(("\n".join(text).strip()+"\n").encode("utf8"))


if __name__=="__main__":
    render(json.loads((OUT/"s25_prefab_audit.json").read_text(encoding="utf8")))
