"""Study settings shared by the desktop panel, CLI and offline worker."""
import math
import numpy as np
from .design import ROOT

STORE = ROOT/"outputs/assembly/studies"
# Each numeric field has a typed default. Choice lists are exhaustive.
FIELDS = {
    "scene": ("自建装配 · 参数扫描与力控", "从编辑初姿独立重算。力矩参考点随测点移动，坐标轴保持世界方向。", [
        ("variable", "扫描变量", "不变", ["不变", "质量 kg", "滑动摩擦", "密度 kg/m³", "线刚度 N/mm",
                                     "角刚度 Nm/rad", "阻尼比", "释放 s", "X 偏移 mm", "Y 偏移 mm", "Z 偏移 mm",
                                     "绕 X 增量 °", "绕 Y 增量 °", "绕 Z 增量 °", "步长 ms", "接触常数 ms", "重力 Z"]),
        ("values", "取值，逗号分隔", "0.2, 0.5, 0.8"),
        ("duration", "时长 s", 2.0), ("force_limit", "合力停机 N · 0 关", 0.),
        ("moment_limit", "力矩停机 Nm · 0 关", 0.),
        ("offset", "局部测点 mm", "0, 0, 0"),
        ("sampling", "采样周期 ms", 5.), ("delay", "传递时延 ms", 10.),
        ("noise", "力标准差 N", .1), ("moment_noise", "力矩标准差 Nm", .003),
        ("bias", "力偏置 XYZ / N", "0, 0, 0"), ("gap", "断采起止 ms", "0, 0"),
        ("seed", "噪声种子", 42), ("repeats", "重复次数", 1),
        ("axis", "柔顺修正轴", "关闭", ["关闭", "X", "Y", "Z"]),
        ("target", "带符号目标力 N", 5.), ("gain", "增益 mm/(N·s)", 2.),
        ("stroke", "最大修正 ±mm", 4.), ("control_start", "开始修正 s", .5)
    ]),
    "sixd": ("V7 · 六自由度探触纠偏", "固定 D 件 STL 与 V2 夹具。共用探触快照，对比视觉、三轴力、六轴力矩和首触记忆。", [
        ("direction", "偏移方向", "+X", ["+X", "-X", "+Y", "-Y"]), ("offset", "偏移 mm", 5.),
        ("yaw", "视觉偏航 °", 5.), ("yaw_error", "偏航残差 °", 0.),
        ("roll", "横滚 °", 0.), ("pitch", "俯仰 °", 0.),
        ("mu", "摩擦系数", .18), ("tau", "接触常数 ms", 3.),
        ("gate", "释放测力周期", "1 ms", ["1 ms", "10 ms"])
    ]),
    "joint": ("V7 · 斜向联合筛选", "六自由度 D 件。同步相机误差和首触历史，比较 B4-A、B5-N、V7 与首触方向。", [
        ("parent", "开发场景编号", "0", list(map(str,range(48)))),
        ("mode", "对照组", "原四法", ["原四法","补充对照"])
    ]),
    "height": ("V7 · 柱高与连续误差", "固定同一初姿与扰动，切换柱高，编号 16–31 加入倾斜和槽口检查。连续误差超出原离散假设。", [
        ("parent", "物理起点", "0", list(map(str,range(32)))),
        ("height", "柱高 mm", "20", ["20","30","40"]),
        ("feed", "进给轨迹", "原轨迹", ["原轨迹","H20 分段"]),
        ("tilt", "高位姿态", "保留倾角", ["保留倾角","参考调平"]),
        ("lateral", "横向力释放检查", "关闭", ["关闭","启用"])
    ]),
    "p0": ("V7 · P0 夹具与策略对照", "V2 外槽和中心柱。先探测，再从同一物理状态分支。对照原版 12 种策略、边界偏差或接触敏感性。", [
        ("experiment", "实验组", "配对", ["配对", "边界", "敏感性"]),
        ("parent", "配对母场景", "0", [str(i) for i in range(32) if i not in (16, 17, 24, 25)]),
        ("edge_id", "边界母场景", "9", list(map(str, range(16)))),
        ("bias_id", "视觉偏差编号", "1", list(map(str, range(8)))),
        ("sensitive", "敏感性母场景", "9 / 1", ["9 / 1", "11 / 0"]),
        ("tau", "接触常数 ms", 5.), ("mu", "摩擦系数", .18), ("rep", "种子偏移编号", 0)
    ]),
    "recovery": ("V7 · D05 闭环与故障恢复", "原版 B4-R 开发例。10 ms 决策，含视觉、力觉和跟踪到达队列。理想输入，旧 D 件。", [
        ("scenario", "中断场景", "标准五组", ["标准五组", "nominal", "short_outage", "long_outage",
                                           "seating_vision_outage", "seating_wrench_outage", "自定区间"]),
        ("vision", "视觉起止 ms", "300, 480"), ("wrench", "力觉起止 ms", "0, 0")
    ]),
    "geometry": ("V7 · S0 公共动作与裕量", "局部 XY 凸外轮廓与匹配槽。对每个误差状态覆盖连续偏航区间，比较受限平移与候选转角。", [
        ("profile", "轮廓", "旧 D · 25 点", ["旧 D · 25 点", "V2 · 六边形", "当前测量件", "矩形 40 × 20", "自定顶点"]),
        ("polygon", "顶点 x,y · 换行", "-20,-10\n20,-10\n20,10\n-20,10"),
        ("states", "误差 x,y,偏航°", "0, 0, 0"),
        ("yaw_span", "偏航半宽 °", 6.), ("radius", "平移误差半径 mm", 0.),
        ("gap_mm", "单边隙 mm", 2.), ("limit", "各轴限幅 ±mm", 10.),
        ("angles", "补偿候选 °", "0"),
        ("bore", "同心圆孔与柱", "关闭", ["关闭", "启用"]),
        ("inner_radius", "孔半径 mm", 25.), ("post_radius", "柱半径 mm", 22.)
    ]),
    "predict": ("V7 · 六维预测与辨识", "D04 复核 48 个历史母场景，P0 重新生成 24 条 V2 激励轨迹并拟合。均保留分层六通道指标。", [
        ("dataset", "数据源", "D04", ["D04", "P0"])
    ]),
    "fasttrack": ("V6 · FastTrack 恢复分支", "从 136 个开发母场景中选择。各策略共享前 1400 ms，逐条运行独立验收。", [
        ("parent", "母场景", "S1_001", "parents"), ("budget", "预算 ms", "4200", ["3600", "4200", "5000"]),
        ("latency", "复看时延 ms", "60", ["60", "240", "全部"]),
        ("policy", "策略", "全部", ["全部", "once", "look", "retry", "B4", "B5", "W", "high_prop", "probe_prop"])
    ]),
    "paired": ("V5.4 · P / I 配对纠偏", "P 圆件、I 异形件。对同一物理快照比较 13 种策略，含采样延迟、噪声及几何验收。", [
        ("task", "工件", "I", ["P", "I"]), ("yaw", "I 件初始偏航", "偏转", ["偏转", "零"]),
        ("method", "策略", "全部", ["全部", "vision", "pose", "current", "filtered", "moment", "history",
                                   "short", "long", "active", "probe", "wait", "reobserve", "exit"])
    ]),
    "surface": ("V5.4 · S 曲面恒力跟踪", "正弦曲面沿弧长扫描。一维法向接触模型，统计覆盖、失接和跟踪误差。", [
        ("disturbance", "扰动方向", "height", ["height", "lateral"]),
        ("method", "策略", "全部", ["全部", "vision", "current", "filtered", "recover"]),
        ("target", "法向目标 N", 3.), ("wave", "波幅 mm", 3.)
    ]),
}
for key in ("paired", "surface"):
    FIELDS[key][2].extend([
        ("profile", "噪声档", "base", ["base", "stress"]), ("camera", "视觉误差 mm", "3", ["0", "1", "3", "5"]),
        ("block", "方向编号", "0", list(map(str, range(8))))
    ])


def choices(row):
    if len(row) < 4:
        return []
    if row[3] == "parents":
        from experiments.fasttrack import groups
        return list(groups())
    return row[3]


def settings(key, overrides=None):
    values = {}
    overrides = dict(overrides or {})
    for row in FIELDS[key][2]:
        name, title, default = row[:3]
        value = overrides.pop(name, default)
        if isinstance(default, str):
            if not isinstance(value, str) or (len(row) > 3 and value not in choices(row)):
                raise ValueError(title+" 选项无效")
        else:
            if type(value) not in (int, float) or not math.isfinite(value):
                raise ValueError(title+" 必须是有限数")
            if isinstance(default, int) and int(value) != value:
                raise ValueError(title+" 必须是整数")
            value = type(default)(value)
        values[name] = value
    if overrides:
        raise ValueError("未知参数 "+", ".join(overrides))
    return values


def numbers(text, n=None):
    vals = [float(x.strip()) for x in text.replace("，", ",").split(",")]
    if not np.isfinite(vals).all() or (n and len(vals) != n):
        raise ValueError(f"应填 {n or '若干'} 个有限数值，用逗号隔开")
    return vals


def interval(text):
    a, b = numbers(text, 2)
    if a == b == 0:
        return None
    if not 0 <= a < b:
        raise ValueError("中断区间应为 起点, 终点，输入 0,0 表示关闭")
    return a, b
