# Doosan 视觉力觉接触操作研究

**2026-12-28 · [W2 迁移与 W3 跨平台复算](docs/windows_reproduction/README.md)**　[操作手册第 137–138 页](docs/operation_manual.pdf#page=137) 收录 STEP 环境、历史核对、全量留出集重跑与续跑命令。

**2026-12-28 · [Windows 离线启动与论文复核](docs/operation_manual.pdf#page=135)**　在本目录用 PowerShell 执行 `.\run_windows.cmd assembly_lab` 或 `.\run_windows.cmd viewer`。解释器选 `.venv-win\Scripts\python.exe`。实机脚本仍依赖 Linux。

**2026-12-28 · [Windows Git 工作副本核对](docs/operation_manual.pdf#page=134)**　仅检出 `doosan_contact_learning`，已配置本机 Git 环境并与 `origin/main` 同步。

**2026-12-27 · [硬件通信检查](docs/evidence/connectivity/20261227.md)**　M0609、D435i 彩色与深度、XJC 和因时夹爪均返回数据。IMU 流受 IIO 权限限制。[现场日志（已脱敏）](docs/evidence/connectivity/20261227_public.txt) · [手册第 133 页](docs/operation_manual.pdf#page=133)

**2026-12-26 · [D16 等待期的连续动作诊断](docs/V70/work/diagnosis/README.md)**　7 条受孔柱限制，11 条受联合约束限制。18 条退出均无法靠动作加密消除。实测仍待证。手册第 132 页。

**2026-12-26 · [D15 无发令回放与独立验收](docs/V70/work/shadow/README.md)**　正常选择 48/48 一致，480 条注入故障全部拒绝。现场 H01–H05 证据未齐，D16 校准未启用。手册第 131 页。

**2026-12-26 · [D14 计时与分区核验](docs/V70/work/readiness/README.md)**　10 条复跑轨迹一致。3834 行未绑定物理输入，真实来源独立性待证。手册第 130 页。

**2026-12-26 · [D13 中性库传感消融](docs/V70/work/ablation/README.md)**　新帧假设下 A 成功 48/48，N 47/48，C 30/48。18 次退出损失，未见几何挽回。手册第 129 页。

**2026-12-26 · [D12 接触判向与动力学边界](docs/V70/work/signature/README.md)**　210 个压力目标中 81 成功。倾斜组判向有 8/25 超出假设，方向仅作排序参考。手册第 128 页。

**2026-12-26 · [D11 连续误差账本](docs/V70/work/continuous/README.md)**　完整误差范围覆盖 48/48，合格动作 0/48。下一项核查接触观测。手册第 127 页。

**2026-12-26 · [V7 柱高、连续误差与调平复验](docs/V70/work/height/README.md)**　运行 `./run_assembly.sh --center`，选择「V7 · 柱高与连续误差」，F1 见手册第 126 页。调平后视觉基线与槽口检查各 36/48，冻结 V7 仅 8/48。暂缓扩大旧离散假设对照。下一项做连续误差覆盖和接触类型复核，优先回放编号 25、27。正式留出与实机未启用。

**2026-12-26 · [V7 六自由度斜向联合筛选](docs/V70/work/joint/README.md)**　运行 `./run_assembly.sh --center`，选「V7 · 斜向联合筛选」，F1 见手册第 125 页。48 条开发条件下 V7 通过 36 条，连续平移补解通过 39 条，首触方向通过 48 条。几何收益依赖余量标准。下一步检验连续误差、接触高度和简单规则反向纠偏。正式留出未启用。

**2026-12-26 · [六自由度探触纠偏](docs/V70/work/sixd/README.md)**　后续 V7 动力学实验优先使用装配力学实验中心。运行 `./run_assembly.sh --study sixd`，手册第 124 页。完成 58 个开发起点的四法对照和全组 1 ms 释放测力复验。保留首触能补回末帧卸载时的方向信息。下一项对比相同力矩历史下的名义与鲁棒筛选，并验证斜向误差与噪声。正式留出未启用。

**2026-12-26 · [装配力学](docs/operation_manual.pdf#page=107) 与 [实验中心](docs/operation_manual.pdf#page=115)**　项目根目录运行 `./run_assembly.sh`。导入 STEP、STL、OBJ 或用草图建模。拖动工件调整姿态，数值可输入或点上下箭头。Ctrl+Z 撤销，空格开始，F1 打开说明。

用 `./run_assembly.sh --center` 直接进入实验中心。在「示例参数」选 V7 边界、V2 孔柱或 8 N 偏载压合，点「运行实验」。支持自建装配多段轨迹、参数扫描、定时释放、带延迟的六维载荷与单轴反馈。论文入口包括 V7 P0、D04、D05、S0 截面，V6 FastTrack 和 V5.4 P/I/S。结果独立保存至 `outputs/assembly/studies/`，可重开、对比、导出。原始任务仍有各自的建模与观测假设。均为离线开发，不占用正式留出。详细限制和命令见[手册第 107–123 页](docs/operation_manual.pdf#page=107)。

**2026-12-26 · [V7 主动辨识与接触配对复核](docs/V70/work/p0/README.md)**　28 个常规起点 A 与 V7 均通过。边界组 128 个组合有两次严格评分改善，均对亚微米级穿透敏感。暂缓扩大实验。下一项检查接触持续性、力矩与视觉相容集合及独立几何校验。正式留出和实机未启动。下方旧版进度按历史读取。

**跨对话接续**　输入“开启V70任务”恢复[当前研究记忆](docs/开启V70任务.md)。当前优先验证 V7 接触闭环与几何收益。

**2026-12-25 · [V6.0 理论与执行](docs/V60/work/theory_execution/README.md)**　新方案优先，暂停工件尺寸筛选，已完成工件无关的公共动作判定与观测、成本不确定性三值界，继续推进时序与状态变化理论。旧计划与旧结果保留。

**2026-12-24 · [D 型夹具设计评审](docs/V60/work/fixture_v2/README.md)**　V2 内外单边 3 mm，槽深 20 mm，中心柱 Ø44。V1 单边 5 mm 留作对照。首选 H30、柱 C2、槽 C1，保留 H40 对照。下文旧槽假设仅供追溯。[首触与纠偏反例](docs/V60/work/fixture_v2/contact.md)已核算。下一项核实误差窗口、夹指和台面接口，尚未放行加工或实机。

**2026-12-24 · [FastTrack](docs/V60/Doosan_V60_FastTrack.md) 当前执行入口**　[开发冻结与配对结果](docs/V60/work/fasttrack_results.md) · [范围](docs/V60/work/fasttrack_scope.md) · [任务表](docs/V60/work/tasks.csv) · [现场清单](docs/V60/work/field_pilot/README.md)。B04 已完成 144/144，C 相对高位比例少通过 10 条且平均慢 1.96 ms，停止作为独立实机候选。下一步核实 D 件七通道、触发原帧、独立验收与驱动版本，仅准备 A/B 计量先导。设备未启动，正式留出封存。下方旧计划按历史读取。

[D 型模型核查](docs/V60/work/model_geometry/README.md) 已完成。六边形外轮廓、中孔和侧孔已分开登记。已确认单位 mm，整件沿 Z 轴入匹配外形槽。新配置 d_outer_62x86_v1 仅用于几何，槽设计见夹具 V2，待核实装夹，原冻结参数未改。

**[操作手册 · PDF 图文版](docs/operation_manual.pdf)　|　[Markdown 命令速查](docs/operation_manual.md)**　新启动的工作台按 F1 直达当前模式的操作说明，可复制启动命令。后续每个任务同步更新两版，维护约定见 [AGENTS.md](AGENTS.md)。

**V7.0 · 2026-12-25**　[研究方案](docs/V70/Doosan_V70_Research_Plan.md) · [D01 复盘](docs/V70/D01_现状复盘与范围.md) · [D02 文献与输入](docs/V70/D02_公式与输入核对.md) · [D03 离线模型](docs/V70/D03_离线在线模型.md) · [D04 动态轨迹](docs/V70/D04_动态轨迹预测复核.md) · [D05 问题检查与修复](docs/V70/D05_问题检查与修复.md)。已修复仿真释放触发的位姿时序和保持期间故障检查；闭环接触与现场条件尚未验收。

在项目根目录输入「[继续项目开发V2](docs/继续项目开发V2.md)」恢复研究上下文。若希望直接推进，原有接续方式见[项目交接摘要](docs/继续项目进行.md)。在本项目目录输入「继续项目进行」。

## 当前路线 B · v5.4

**《基于动作可行性预测的接触丰富操作视觉力觉策略学习》**

*Learning Visuo-Force Policies for Contact-Rich Manipulation via Predictive Action Feasibility*

**V5.4 异形件连续恢复 · 2026-12-23**　[研究报告](docs/reviews/20261223_sequence_v1.md) · [分层统计](docs/evidence/sequence/summary.csv) · [手册第 82 页](docs/operation_manual.pdf#page=82)

异形件在 3800 ms 预算下，退让重试在 60 ms 观测档完成 944/1152，挽回 116 次、丢失 0 次。在 240 ms 档完成 825/1152，挽回 0 次、丢失 3 次、超时 124 次。高位再看两档各完成 887/1152。仅限开发仿真。

**下一项**　先登记按剩余时间选择恢复动作的对照。决策只用已知耗时上界和已到达信息，实际时延和能见度另行采样。换方向与噪声种子，比较固定高位复看、固定退让重试和可见规则，记录避免的超时、新增错误与放弃的完成。T43 原帧、T45 现场资料待补，R4 封存，排序训练、正式留出和设备动作继续关闭。

**V5.4 圆销反事实与异形件恢复 · 2026-12-23**　[评审](docs/f76c03a_route_b_progress_review.md) · [圆销复核](docs/reviews/20261223_menu_v1.md) · [异形件复验](docs/reviews/20261223_joint_v1.md) · [现场准备](docs/field_f76c03a.md) · [手册第 79–81 页](docs/operation_manual.pdf#page=79)

圆销原 14 次失败中，四动作可挽回 8 次，6 次全部截断。可见规则未在新增种子和新组合上同时净增完成。异形件固定力觉方向的九动作仍有 6/48 全败。无夹持偏移时复看位置比仅复看角度分别多完成 6、2 次，引入夹持偏移后出现反转。

**V5.4 纠偏触发消融 · 2026-12-23**　[研究报告](docs/reviews/20261223_trigger_v1.md) · [配对统计](docs/evidence/trigger/summary.csv) · [手册第 78 页](docs/operation_manual.pdf#page=78)

四帧均值触发配合四帧方向和 4 mm 纠偏，三批各完成 1592、1594、1600 次，每批 1600 次。相对末帧触发共挽回 21 次，无新增丢失。前两批 17 次未纠偏失败挽回 16 次。仅作开发仿真对照。复核用 `.venv/bin/python -m experiments.trigger_review`。

**V5.4 方向估计消融 · 2026-12-23**　[研究报告](docs/reviews/20261223_direction_v1.md) · [配对统计](docs/evidence/direction/summary.csv) · [手册第 77 页](docs/operation_manual.pdf#page=77)

固定 gate4 末帧触发，四帧均值估计方向在原批完成 1583/1600，新批完成 1587/1600。新批相对单帧挽回 39 次、丢失 3 次。选为后续仿真对照。复核用 `.venv/bin/python -m experiments.direction_review`。

**V5.4 弱接触复验 · 2026-12-23**　[研究报告](docs/reviews/20261223_weak_v1.md) · [配对统计](docs/evidence/weak/summary.csv) · [手册第 76 页](docs/operation_manual.pdf#page=76)

冻结的弱接触 2 mm 规则完成 1518/1600，对照门控 4 mm 完成 1533/1600。新增完成 0 次，丢失 15 次。共同完成平均冲量降低 8.15%，多用 131 ms。未通过跨条件稳定性要求，保留门控 4 mm 作仿真对照。复核用 `.venv/bin/python -m experiments.weak_review`。

**V5.4 圆销首步选择 · 2026-12-23**　[研究报告](docs/reviews/20261223_first_step_v1.md) · [配对统计](docs/evidence/first_step/summary.csv) · [手册第 75 页](docs/operation_manual.pdf#page=75)

当前六轴门控 4 mm 两轮各完成 300/300。事后选优最多降低平均冲量 4.10%、4.77%。事后增加的弱接触 2 mm 规则降低 3.95%、4.63%，平均多用 52 ms，仅限同批开发仿真。复核用 `.venv/bin/python -m experiments.first_step_review`。

**V5.4 指令重放与导纳 · 2026-12-23**　[研究报告](docs/reviews/20261223_response_v1.md) · [配对统计](docs/evidence/response/robustness.csv) · [手册第 74 页](docs/operation_manual.pdf#page=74)

原 5.433 N 峰值差中，固定指令后仍有 4.737 N。4 mm 首步下五种仿真设置均以固定阻尼 50 N·s/m 平均冲量最低，事后逐次选择五种外环最多再降 0.74%–0.94%。仅限开发仿真。复核用 `python3 -m experiments.response_review` 和 `python3 -m experiments.response_robustness`。

**V5.4 分因素复验 · 2026-12-23**　[评审](docs/6600fc0_route_b_progress_review.md) · [三任务复验](docs/reviews/20261223_factorial_v1.md) · [现场核查](docs/field_6600fc0.md) · [手册第 72–73 页](docs/operation_manual.pdf#page=72)

圆销 100 个几何条件各跑两个噪声种子。低噪声下 3 mm 档各法全过，5 mm 档当前六轴配 4 mm 动作每个种子均完成 32/32，同幅三轴均为 0/32。异形件退让复观测完成 38/48，保持偏航 26/48。曲面横向纠偏依赖可观测的几何变化。项目根目录运行 `python3 -m experiments.factorial_review` 和 `python3 -m experiments.cross_check` 复核。

**V5.4 首轮开发 · 2026-12-23**　[毫米级设计](docs/route_b_v5_4_mm_design.md) · [首轮结果](docs/reviews/20261223_mm_paired_v1.md) · [分层计分](docs/evidence/mm_v54/rates.csv) · [手册第 70–71 页](docs/operation_manual.pdf#page=70)

视觉提供粗定位，接触后用力与腕矩纠偏。0、1、3、5 mm 是合成相对误差档位。圆销 3 mm 档上层仅视觉完成 8/16，加入当前三轴力 9/16，加入腕矩 16/16。曲面法向调节不能恢复横向错位，异形件固定偏航时平移纠偏仍会失败。项目根目录用 `python3 -m experiments.mm_evidence` 复核。以下 V5.3 数据只作历史边界研究。

[路线 B 主线与三任务复核](docs/route_b_research.md) · [操作手册第 62 页](docs/operation_manual.pdf#page=62)。P 插销、S 曲面恒力跟踪、I 异形件放置共同验证视觉力觉历史、动作后果预测和共享策略。D2 归入 P 的物理依据与强基线。已复核 84 个开发父组，当前允许集上的固定优先序几乎覆盖全部样本内排序收益。

[三任务同状态分支结果](docs/reviews/20261223_route_b_fork_v1.md) · [手册第 63 页](docs/operation_manual.pdf#page=63)。主批 24 个父状态中 20 个存在首段均合格、后续完成结果分化的动作对。曲面短时扰动补查中，当前力与八帧均值都完成 8/8。简单规则仍可解释选择。

[9371af3 阶段评审](docs/9371af3_route_b_progress_review.md) · [可见信息与续行复核](docs/reviews/20261223_info_v1.md) · [脱敏小表](docs/evidence/9371af3/ablation.csv) · [手册第 64–65 页](docs/operation_manual.pdf#page=64)

已复核 404 条新旧轨迹。P 强反馈和 S 回扫可补救早期失误。I 持续装夹偏差与遮挡补查中，Mx 能区分需要反向纠偏的状态，单帧与多帧均 20/20，实际可辨性未知。项目根目录运行 `python3 -m experiments.info_export` 可核对小表，无需 outputs。

[腕矩独立复核](docs/reviews/20261223_wrist_replication_v1.md) · [手册第 66 页](docs/operation_manual.pdf#page=66)。新增 48 个父状态、144 条分支。参考档原规则完成 56.1%，固定正转 50%，换点 62.5%。弱接触组决定前无接触。运行 `python3 -m experiments.wrist_export` 核对计分。

[主动探触等预算对照](docs/reviews/20261223_active_probe_v1.md) · [手册第 67 页](docs/operation_manual.pdf#page=67)。48 个新父状态、288 条分支。参考档按需探触完成 99.97%，固定回退 87.50%。组合压力下每次探触完成 96.8%，按需探触 88.3%。运行 `python3 -m experiments.probe_export` 核对计分。

[710b5bf 评审](docs/710b5bf_route_b_progress_review.md) · [探触选择与插销减载](docs/reviews/20261223_probe_choice_v1.md) · [手册第 68 页](docs/operation_manual.pdf#page=68)。同一可见 X 已覆盖不同接触状态。遮挡稳定零偏下，触发前校零使按需完成率由 55.21% 升至 87.47%。40 μm 探触在 16/48 个父状态提前越界。新插销配对中向心相对保持降低平均横向冲量 54.9%。运行 `python3 -m experiments.choice_export` 核对小表。

[探触选幅与几何可行性](docs/reviews/20261223_probe_size_v1.md) · [手册第 69 页](docs/operation_manual.pdf#page=69)。新批 48 个父状态、576 条分支。组合扰动、槽位误差 ±4 μm 下，同一轴向力触发的预测选幅完成 77.70%，固定 40 μm 为 74.45%，位置补偿为 78.35%。运行 `python3 -m experiments.size_export` 复核计分。


[D2 路径决策与 E 恢复对照](docs/reviews/20261223_V53_D2_v1.md) · [理论与反例](docs/path_decision_theory.md) · [现场测量](docs/field_D2.md) · [手册第 60–61 页](docs/operation_manual.pdf#page=60)。运行 `.venv/bin/python -m experiments.path_review` 复核 228 次启动。条件选择兼顾接触和节拍，腕矩未改变本批恢复动作。

[建议原稿](docs/route_b_v5_3_analysis_and_recommendations.md) · [执行安排](docs/route_b_v53_execution.md) · [模型覆盖与空集](docs/reviews/20261223_V53_v1.md) · [自由推进 A1](docs/reviews/20261223_V53_A_v1.md) · [手册第 56 页](docs/operation_manual.pdf#page=56)

运行 `.venv/bin/python -m experiments.check_v53` 核查归档。[三平移开发复盘](docs/reviews/20261223_V53_B_v1.md)已完成。两批复核和制图命令见[手册第 57 页](docs/operation_manual.pdf#page=57)。

[单轴调姿复盘](docs/reviews/20261223_V53_C_v1.md) · [手册第 58 页](docs/operation_manual.pdf#page=58)。运行 `.venv/bin/python -m experiments.pitch_review` 核对同初态对照与刚性回放。

[D 阶段双向倾角复盘](docs/reviews/20261223_V53_D_v1.md) · [手册第 59 页](docs/operation_manual.pdf#page=59)。运行 `.venv/bin/python -m experiments.biaxial_review` 复核 46 对。

### V5.2 及前期依据

[研究修订稿](docs/route_b_v5_2_research_plan.md) · [阶段复盘与执行修订](docs/reviews/20261222_V52_v1.md) · [理论与反例](docs/theory_note.md) · [证据台账](docs/claim_evidence.csv) · [手册第 52 页](docs/operation_manual.pdf#page=52)

运行 `.venv/bin/python -m experiments.review_v52` 只读复核两次停止事件并生成八工况测量卡。

[执行方案原文](docs/implementation_plan_route_b.md) · [执行调整及 T21 交接](docs/route_b_execution.md) · [任务表](docs/tasks.csv) · [T32 评审记录](docs/decision_t32.md) · [操作手册第 20 页](docs/operation_manual.pdf#page=20)

2026-12-22 起采用路线 B。研究圆销插入、曲面恒力跟踪和异形件受约束就位，优先检验几何误差传播能否在有效进度非劣时减少目标超限。腕矩能否排除改变决定的错误接触解释另行验证。训练、跨任务泛化和实机效果均待验证。V4 的 Markdown、PDF、DOCX 供早期实验查阅。

[插销延长窗口与阻力分解](docs/reviews/20261223_horizon_v1.md) · [T45 资料初审](docs/reviews/20261223_T45_v1.md) · [手册第 55 页](docs/operation_manual.pdf#page=55)

**当前进度**　原编号完成 36/53，新增子项完成 17/22。[T38c 与 T40 开发先导](docs/reviews/20261223_overnight.md)已完成，T41 未冻结，T42 暂停。[手册第 54 页](docs/operation_manual.pdf#page=54)。[R4 决定](docs/decision_t32.md)保持排序训练暂停，动作放行关闭。

- [T39 三任务独立回合](docs/reviews/20261222_T39_v1.md)已完成开发回归。运行 `.venv/bin/python -m experiments.episode`，9 个旧工况、18 回合、55 次决定，1 组发生执行分歧。见[手册第 53 页](docs/operation_manual.pdf#page=53)。
- [T43 历史停止追溯](docs/reviews/20261222_T43_v1.md)已核对两次运行、691 行记录。两次均缺触发帧，根因未知。项目目录运行 `.venv/bin/python -m experiments.hardware_log_audit`，详见[手册第 50 页](docs/operation_manual.pdf#page=50)。
- [T44 三套工装测量设计](docs/reviews/20261222_T44_v1.md)含[工装示意图](docs/assets/t44.png)和[量具分辨率表](docs/fixture_measurements.csv)。运行 `.venv/bin/python docs/fixture_plan.py` 核对 15 项设计，实测 0 项。见[手册第 51 页](docs/operation_manual.pdf#page=51)。

[T21 三任务数据契约](docs/data_contract.md)和 [T21a 七个接口](docs/task_interfaces.md)已通过小样例校验。[T21b 局部动作与坐标](docs/local_actions.md)已完成。[T22 插销先导采集](docs/peg_pilot.md)已完成。[T23 载荷辨识](docs/load_model.md)已完成，孔内误差高于保持基线。[T23a 物理尺度审查](docs/scale_audit.md)已完成。[T22a 双标签采集](docs/peg_dual.md)已完成。[T23b 扩展辨识](docs/identify_dual.md)已完成，[T24 独立家族残差校准](docs/calibration.md)已完成，存在欠覆盖与漏峰。[T25 载荷包络与容限下界](docs/envelope.md)已完成，动作放行保持关闭。已采纳 [v5.1 评审](docs/route_b_v5_1_review.md)，[T25a 复盘](docs/reviews/20261222_R1_v1.md)完成。[T25c 动作适用域](docs/action_domain.md)已完成。[T24a 峰值校准](docs/peak_audit.md)已完成，孔内仍有欠覆盖。[T24b 误差分解](docs/error_budget.md)完成。[T25b 与 R2 复盘](docs/reviews/20261222_R2_v1.md)完成。[T26 离线候选筛选](docs/candidates.md)完成。[T27 基线对照](docs/baselines.md)完成。[T28 常规法、前瞻与外部方法方案](docs/baseline_card.md)完成。[T29 同状态分支](docs/branch.md)完成。[T30 收益与事件标签](docs/labels.md)完成。[T30a 三任务独立终点](docs/endpoints.md)和 [R3 复盘](docs/reviews/20261222_R3_v1.md)完成。[T31 动作前匹配](docs/matching.md)完成。[T32 筛选混淆与学习空间初评](docs/reviews/20261222_T32_v1.md)完成，复算见[手册第 43 页](docs/operation_manual.pdf#page=43)。[T32a 独立复核](docs/reviews/20261222_T32a_v1.md)完成，见[手册第 44 页](docs/operation_manual.pdf#page=44)。[T32c 曲面最小环境](docs/surface.md)和 [R5 曲面复盘](docs/reviews/20261222_T32c_v1.md)完成，见[手册第 45 页](docs/operation_manual.pdf#page=45)。[R4 曲面独立诊断](docs/reviews/20261222_R4_surface_v1.md)完成，见[手册第 46 页](docs/operation_manual.pdf#page=46)。[T32e 实机可测性核对](docs/reviews/20261222_T32e_v1.md)完成，见[手册第 47 页](docs/operation_manual.pdf#page=47)。[T32b 固定小倾角与力矩增量诊断](docs/reviews/20261222_T32b_v1.md)完成，见[手册第 48 页](docs/operation_manual.pdf#page=48)。[T32d 受约束就位](docs/reviews/20261222_T32d_v1.md)完成，见[手册第 49 页](docs/operation_manual.pdf#page=49)。T32 子项全部完成。项目根目录运行 `.venv/bin/python docs/check_route.py` 可只读检查任务表。下方保留既有操作与历史结果。

## 启动三维仿真界面

在 Ubuntu 图形桌面运行以下命令。项目虚拟环境中已有 PyQt5 和 MuJoCo，无需启动 ROS 或连接机械臂。

```bash
cd /home/hzy/Code/Doosan/doosan_contact_learning
./run_viewer.sh
```

顶部下拉框切换 [T06 空场运动](outputs/viewer/approach_1040_20261221T080930_074200Z.png)、[T07 直孔静态接触](outputs/viewer/probe_20261221T080929_387647Z.png)、[T08 同轴动态插入](outputs/viewer/bore_1600_20261221T081555_939324Z.png) 和 [T09 倒角接触检查](outputs/viewer/chamfer_20261221T082034_480380Z.png)。四种模式都用 MuJoCo 渲染三维几何。左键旋转，右键平移，滚轮缩放。按 R 复位视角。世界系 W 与任务系 T 可分别开关。

- **T06** 默认在内存中运行一次动力学积分，停在第 0 步。按空格播放或暂停，左右键逐步查看，Home 回到起点。可以拖动时间条或点击曲线定位。默认 0.25 倍速，可改为 0.1 至 2 倍速并循环。白色虚线为销尖经过的路径，金色点为销尖，橙色虚线环为虚拟孔口。回放按物理步恢复状态并正向求解，屏幕刷新率不影响原始轨迹。Z 伺服力来自位置执行器，空场接触力为零。
- **运行记录** 点“打开运行记录”选择 `outputs/approach_free/` 或 `outputs/approach_bore/` 下某次已完成的运行目录。程序检查配置、模型和采样表的文件摘要、模型内容、时间轴及数值。原始记录只读。截图保存在 `outputs/viewer/`。
- **T07** 默认 X 偏移 +0.60 mm、深度 5 mm。点击“同轴”清除偏移，再拖动右侧方形区域或滑块。虚线圈表示圆销中心的名义间隙范围。向上移动销尖至负深度，可观察偏心但未触壁的情形。改变孔壁分段时保持相机和销位置。界面内置四种默认工装，自定义扫描配置仅作用于命令行实验。
- **接触读数** 红点表示接触点，橙色箭头为孔壁对圆销的施力方向，长度固定。标记直接投影在画面上，便于查看背面或孔内接触。侧向合力由三平移轴模型的 X、Y 约束力合成。静态模式直接设定位置后执行 `mj_forward`，不积分。数值受穿入量、接触参数、质量及分段影响，不能当作真实工件载荷或六维力传感器读数。

```bash
./run_viewer.sh --probe
./run_viewer.sh --run outputs/approach_free/20261221T075205_955079Z_6e5fc9ba1ce1 --time 1.04
./run_viewer.sh --snapshot --time 1.04
QT_QPA_PLATFORM=offscreen MUJOCO_GL=egl ./run_viewer.sh --probe --snapshot
VIEWER_GUI_TEST=1 .venv/bin/python -m unittest discover -s tests -v
```

[本机图形测试日志](outputs/viewer/tests.log) 包含界面播放、切换工装、接触力方向、读取记录与文件改动检测。普通无窗口测试默认跳过图形交互一项。

### 机械臂资产核查

当前界面只使用三平移自由度的圆销。未建模 M0609 的关节、惯量、夹持变换、末端姿态和腕部传感器。未连接硬件。

本机 `/home/hzy/Code/manipulator_occupancy/urdf/m0609_white.urdf` 包含 6 个转动、5 个固定及 2 个移动关节。10 个本体 DAE 位于该目录下的 `meshes/m0609_white/`，URDF 的 `../meshes/m0609_white/` 相对路径无法直接解析。夹爪的 `./meshes/gripper/gripper_base_link.STL` 缺失，`./meshes/doosan/gripper_base_link.STL` 为同名候选，尚未核实尺寸、坐标和碰撞形状。原始文件保持不变，工作台不依赖这些资源。

## 工作目录约定

所有新程序、模型、数据、实验记录和文稿都放在本项目内。上级目录中的既有工程与归档只读参考。项目运行不依赖旧工程的代码或构建目录。

| 路径 | 用途 |
|---|---|
| `contact_sim/` | Python 三维接触仿真及验证入口 |
| `viewer/`、`run_viewer.sh` | 本地三维回放、直孔接触检查及截图 |
| `configs/fixture_scan.json` | T07 直孔参数、分段与扫描步长 |
| `outputs/fixture_scan/` | T07 直孔模型、静态记录和截面图 |
| `configs/peg_debug.json` | 直孔静态预检配置 |
| `configs/approach_free.json` | T06 空场跟随参数及独立运行配置 |
| `experiments/` | 离线实验入口及通用运行记录器 |
| `tests/` | 自动化测试 |
| `outputs/geometry/<UTC 时间>/` | 每次静态检查单独保存 MuJoCo 模型和 JSON 报告 |
| `outputs/frames/<UTC 时间>/` | T03 销尖深度、T04 坐标变换的核验记录 |
| `outputs/approach_free/<UTC 时间>_<唯一编号>/` | 空场运动逐步数据、模型与跟踪曲线 |
| `outputs/peg_debug/<UTC 时间>_<唯一编号>/` | 每次静态预检的独立记录，包括失败记录 |
| `.venv/` | 本机项目专用 Python 3.10 虚拟环境 |
| `requirements.txt` | 本次运行的依赖版本 |

## 复跑

本机已建好虚拟环境。在项目根目录执行，无需激活 Conda 或安装全局软件包。

```bash
cd /home/hzy/Code/Doosan/doosan_contact_learning
.venv/bin/python -m unittest discover -s tests -v
.venv/bin/python -m contact_sim.check
```

若在另一台机器重建，先用 Python 3.10 执行 `python3.10 -m venv .venv`，再执行 `.venv/bin/python -m pip install -r requirements.txt`。

## 当前检查范围

固定圆销姿态，只保留三个平移自由度。孔壁用 32 块相切排列的长方体近似，内腔中空。销半径 5 mm，孔内切半径 5.5 mm，径向间隙 0.5 mm。这些是环境验证用的示例尺寸。模型和输出坐标以米计，原点为孔中心，孔轴为 Z。

- 同轴时将销中心从 −20 mm 到 +20 mm 按 1 mm 间隔取样，共 41 个静态位置，预期无接触。
- 销中心位于孔中部时，沿 ±X 和 ±Y 各偏移 0.4 mm 和 0.6 mm，共 8 个位置，预期前者无接触、后者有接触。
- `model.xml` 可单独加载。`report.json` 记录环境版本、每个位置的坐标、期望接触状态和实际接触点数量。

## T03　销尖与插入深度

世界系原点在孔板中心，圆销沿世界系 −Z 推进。销尖取圆销下端面中心。固定姿态时，销尖的 X、Y 与销中心一致，Z 为中心高度减去销半长。深度取孔口平面高度减去销尖高度，保留正负号。

| 销中心 Z（mm） | 销尖 Z（mm） | 轴向深度（mm） |
|---:|---:|---:|
| 20 | 8 | −3 |
| 17 | 5 | 0 |
| 12 | 0 | 5 |

使用 `mj_forward` 已更新的实际几何中心，所有输入输出均为米。

```python
from contact_sim.frames import measure_insertion

measurement = measure_insertion(data.geom("peg").xpos)
tip_world_m = measurement.tip_world_m
depth_m = measurement.depth_m
```

默认销半长 12 mm，孔口高度 5 mm。换工装时传入对应的 `half_length_m` 和 `entry_z_m`。横向错位时也可能得到正深度，因此还要单独检查销尖是否处于有效孔腔内。

[41 个高度的核验记录](outputs/frames/20261221T073727_640587Z/depth.csv)只涉及静态几何。

## T04　右手任务坐标系与单位

插销任务系 T 的原点在孔口中心，世界坐标为 (0, 0, 0.005) m。任务系的三个正轴分别沿世界系 +X、−Y、−Z。销尖的任务系 Z 坐标即 T03 的有符号深度。

| 输入量 | 从世界系 W 到任务系 T | 从任务系 T 到世界系 W |
|---|---|---|
| 位置点 | `point_to_task`，先减原点再旋转 | `point_to_world`，先旋转再加原点 |
| 位移、方向、力或同一参考点的力矩 | `vector_to_task`，仅旋转 | `vector_to_world`，仅旋转 |

```python
from contact_sim.frames import insertion_frame, validate_units

validate_units({"length": "m", "time": "s", "angle": "rad", "force": "N", "torque": "N·m"})
frame = insertion_frame()
tip_task_m = frame.point_to_task((0.0002, -0.0001, 0.008))  # (0.0002, 0.0001, -0.003)
step_world_m = frame.vector_to_world((0, 0, 0.001))         # (0, 0, -0.001)
loads = frame.force_components((-3, 4, 12))                  # 阻力 12 N，侧载 5 N
```

力的方向按环境施于工具定义。阻力为任务系力的 Z 分量取负，侧载为 XY 分量的模。以上为手算校验数据。力矩换参考点需要另行计算力臂项。

其他姿态可用 `TaskFrame(origin_world_m, advance_world=..., x_hint_world=...)`。推进方向确定 +Z，横向参考投影到垂直于 +Z 的平面后确定 +X，+Y 由 +Z 叉乘 +X 得到。零方向和近共线输入会被拒绝。

载入外部配置时先用 `validate_units` 检查完整单位声明。数值接口按 SI 接收三维实数向量，拒绝错误维度和非有限值。若数据把毫米数值误标为米，单靠标签无法识别，还需结合具体工装的尺寸范围检查。

[T04 校验结果](outputs/frames/20261221T074105_130410Z/validation.json) · [测试日志](outputs/frames/20261221T074105_130410Z/tests.log) · [任务清单](docs/tasks.csv)

## T05　配置与实验记录

在项目根目录运行。第一条命令读取默认配置，第二条演示如何从已保存的配置副本复跑。两次都会新建目录。

```bash
out=$(.venv/bin/python -m experiments.peg_debug)
cat "$out/summary.json"
.venv/bin/python -m experiments.peg_debug --config "$out/config.json"
```

默认直孔预检在两个世界系中心位置之间等距取 9 个静态样本。销中心从 20 mm 降至 12 mm，预期销尖深度从 −3 mm 到 5 mm，沿途无接触。起点应在孔口上方，目标销尖须在板厚范围内且横向偏差小于径向间隙。此检查只覆盖离散位置，不能推断两点之间或动态跟随时的接触情况。

| 配置字段 | 默认值与检查方式 |
|---|---|
| `schema_version`、`fixture_id`、`units` | 版本 1、直孔 straight_bore_v1、T04 的完整 SI 单位声明 |
| `initial_center_world_m`、`target_center_world_m`、`scan_points` | 三维位置，单位 m，采样数至少为 2 且包含两端 |
| `physics_dt_s`、`control_dt_s` | 0.001 s 和 0.020 s。模型保存物理步长，检查每个控制周期对应整数个物理步 |
| `move_duration_s`、`hold_duration_s`、`seed` | 2 s、0.2 s 和 37。时长须为正整数个控制周期。静态预检不推进仿真时间，也不使用随机扰动 |

运行开始时创建 `manifest.json`，记录运行标识、时间、环境版本、参数及源码摘要。结束后写入耗时、状态、停止原因和输出文件摘要。复跑前可从记录中的 `source_sha256` 核对当前源码版本。配置副本不会自动恢复旧版代码。

- `config.json` 保留原始输入。`model.xml` 可独立载入。`samples.csv` 逐点记录中心、销尖、深度及接触数量。
- `summary.json` 保存结果，`events.csv` 记录事件。可在 `notes.md` 追加说明，图表放在 `figures/`。
- 配置或扫描失败时，程序返回非零退出码并打印目录。`error.txt` 保存异常栈，已生成的数据仍在。若进程被强制终止，状态可能停留在 `running`，不可当作已完成。

**验收记录**　[首次运行](outputs/peg_debug/20261221T074622_286719Z_c937141b21e3/manifest.json)与[复跑](outputs/peg_debug/20261221T074622_490504Z_d8547b5e30c1/manifest.json)的配置、模型、采样表和结果摘要逐字节一致。[故意将长度单位改为 mm 的失败测试](outputs/peg_debug/20261221T074622_697684Z_f7346c8851e3/manifest.json)在建模前退出，默认配置保持不变。

## T06　无孔壁的动态位置跟随

[空场配置](configs/approach_free.json)与静态预检分开。默认用 0.1 kg 等效质量和三个平移关节，关闭重力、关节额外阻尼、导纳与噪声。使用 MuJoCo 位置执行器施力，Kp = 160 N/m，Kd = 8 N·s/m。实际位姿只在初始化时赋值，之后使用 `mj_step` 积分。无实际孔板，深度沿用 T03 的虚拟孔口参考平面，不能据此判断插入成功。

```bash
out=$(.venv/bin/python -m experiments.approach)
cat "$out/summary.json"
.venv/bin/python -m experiments.approach --config "$out/config.json"
```

### 轨迹与时间对齐

中心高度从 20 mm 到 12 mm。前 2 s 用三次平滑曲线 s = 3r² − 2r³，r 为归一化时间。之后保持目标 0.2 s。位置指令每 20 ms 更新一次，两个更新时刻之间保持上次值。伺服力每 1 ms 按当时状态计算。原始数据使用 SI 单位，图中换算为 mm 与 mm/s。

- `ref_*` 为连续参考及解析速度，`cmd_*` 为实际下发的离散位置目标，`x_m/y_m/z_m` 和 `vx_m_s/vy_m_s/vz_m_s` 为实际位置和速度。
- `error_m` 表示下发指令与实际位置之差的三维模长，`path_error_m` 使用连续参考计算。每轴有符号误差为指令减实际位置。
- `servo_*_n` 为执行器广义力，`constraint_norm_n` 为三平移轴的约束力模长。空场下后者应为零，即使执行器正在施力。
- 每行位置、速度与施力对应同一求解时刻。最后一行只做正向求解，记录 2.2 s 终点。共 2,200 个积分步，2,201 行状态和 110 次指令更新。

### 本机实验结果

[运动曲线](outputs/approach_free/20261221T075205_955079Z_6e5fc9ba1ce1/figures/tracking.png) · [逐步数据](outputs/approach_free/20261221T075205_955079Z_6e5fc9ba1ce1/samples.csv) · [运行清单](outputs/approach_free/20261221T075205_955079Z_6e5fc9ba1ce1/manifest.json) · [复跑记录](outputs/approach_free/20261221T075206_939926Z_d5b5e8a6801a/manifest.json)

| 试验 | 积分步长 | 指令周期 | 峰值跟踪误差 | 中段 Z 速度峰峰值 | 末端误差 |
|---|---:|---:|---:|---:|---:|
| [空场基准](outputs/approach_free/20261221T075205_955079Z_6e5fc9ba1ce1/summary.json) | 1 ms | 20 ms | 0.3569 mm | 0.5410 mm/s | 0.0553 μm |
| [积分步长减半](outputs/approach_free/20261221T075207_938516Z_386a485b455c/summary.json) | 0.5 ms | 20 ms | 0.3583 mm | 0.5317 mm/s | 0.0473 μm |
| [指令周期减半](outputs/approach_free/20261221T075209_130930Z_410b73d01a96/summary.json) | 1 ms | 10 ms | 0.3267 mm | 0.1753 mm/s | 0.0462 μm |

中段取 0.96–1.04 s 内 Z 速度最大值减最小值。基准保持阶段的位置误差从 28.20 μm 降至 0.0553 μm。三组均无接触，约束力为零。基准与复跑的配置、模型、采样、摘要及图片逐字节一致。

按固定指令区间的临界阻尼解析解复核，1 ms 与 0.5 ms 积分时，指令更新边界的最大 Z 位置数值偏差分别为 2.85 μm 与 1.42 μm。该偏差衡量积分误差，和上表中相对指令的跟踪误差是两个量。结果仅代表当前理想仿真模型。

## T07　参数化直孔与静态扫描

```bash
out=$(.venv/bin/python -m experiments.fixture_scan)
cat "$out/summary.json"
.venv/bin/python -m experiments.fixture_scan --config "$out/config.json"
```

[直孔参数](configs/fixture_scan.json) 使用 SI 单位。圆销半径、长度、孔内切半径、板厚、壁厚和分段数由 [StraightBore](contact_sim/fixture.py) 校验。孔半径减去圆销半径得到径向间隙 c，默认 0.5 mm。默认 32 段工装与原 T02 模型 XML 逐字节一致。基准扫描始终独立使用原始尺寸。

在 32 和 64 段模型上分别令 +X 对准壁面中心或接缝，后者旋转半个分段角。每种模型取同轴一次及 0.8c、1.2c、2c 各八个方向，斜向偏移按径向距离分解。每条路径从销尖深度 −3 mm 到 +10 mm，步长 0.25 mm，共 53 个位置。各点独立重置后求解。四种模型共计 5,300 次摆位。

| 默认模型验收 | 实测 |
|---|---|
| 原 41 个同轴位置和 8 个横移位置 | 49 项全部符合预期 |
| 同轴及 0.4 mm 径向偏移 | 全部 1,908 个位置均无接触 |
| 0.6 mm 与 1.0 mm 径向偏移 | 负深度 768 点无接触，正深度 2,560 点均接触 |
| 超间隙且销尖恰好在孔口平面 | 64 点记录原始值，因恰好相切不参与判定 |
| 首次检测到接触的采样位置 | 64 条超间隙路径均为 +0.25 mm，受扫描步长限制 |

`fixture_scan.csv` 中的 `first_hit` 只表示这条路径的首个接触样本。几何编号与对应 XML 配套使用。穿入量为该点所有接触中最大的几何重叠深度，与销尖进入孔口的轴向深度分别记录。截面与俯视图采用首个分段模型，在 45°、1.2c 偏移下绘制，圆形轮廓表示名义几何。

[49 点基准](outputs/fixture_scan/20261221T080758_681705Z_2adf26bd708d/baseline.csv) · [扫描数据](outputs/fixture_scan/20261221T080758_681705Z_2adf26bd708d/fixture_scan.csv) · [截面与俯视图](outputs/fixture_scan/20261221T080758_681705Z_2adf26bd708d/figures/fixture.png) · [汇总](outputs/fixture_scan/20261221T080758_681705Z_2adf26bd708d/summary.json) · [复跑](outputs/fixture_scan/20261221T081003_511524Z_9dc2f877e6c3/manifest.json)

两次运行的 4 个 XML、两份 CSV、图和摘要逐字节一致。

## T08　同轴动态插入与空场对照

```bash
./run_viewer.sh --bore
out=$(.venv/bin/python -m experiments.approach --bore)
./run_viewer.sh --run "$out" --time 1.6
.venv/bin/python -m experiments.approach --bore --config configs/approach_bore_half_dt.json
```

界面中选择 T08，按空格开始。半透明孔壁仅改变显示。右侧前两张图叠加直孔和空场的实际高度、轴向速度，第三张图表示直孔中指令与实际位置之差的模长。Z 伺服力由执行器产生，接触与约束力另行记录。

模型将 T07 默认 32 个孔壁几何体加入 T06 三平移轴位置伺服系统，保留 0.1 kg 质量、零重力与 20 ms 指令周期。两个模型从相同初态独立积分，检查每步指令、位置、速度、销尖深度、接触点数及约束力。位置和深度差容限为 10⁻¹² m，速度差容限为 10⁻¹² m/s，最终目标误差限为 1 µm。仅验证理想同轴自由进入，不涉及倒角导入、姿态纠偏或力控。

| 步长 | 状态数 | 首个非负深度样本 | 末端实际深度 | 同步深度差峰值 | 接触样本数 |
|---|---:|---:|---:|---:|---:|
| [1 ms](outputs/approach_bore/20261221T081552_581987Z_8a41f95ce1d4/summary.json) | 2201 | 0.891 s | 4.999945 mm | 0 | 0 |
| [0.5 ms](outputs/approach_bore/20261221T081554_555829Z_43bb4c4340d0/summary.json) | 4401 | 0.8915 s | 4.999953 mm | 0 | 0 |

两组的约束力峰值均为 0 N。同一步长下，所有原有采样列均与 T06 对应归档一致。单独的碰撞测试将 X 偏移设为 0.6 mm，超过 0.5 mm 径向间隙，确认会产生接触及非零约束力。该测试绕过同轴输入检查，不计入上述两组。

[逐步记录](outputs/approach_bore/20261221T081552_581987Z_8a41f95ce1d4/tracking.csv) 中原列为直孔结果，`free_*` 为同步空场结果，`delta_depth_m` 为直孔深度减空场深度。两次 1 ms 运行的模型、配置、物理参数、轨迹、摘要和图逐字节一致。

[对照图](outputs/approach_bore/20261221T081552_581987Z_8a41f95ce1d4/figures/comparison.png) · [物理参数](outputs/approach_bore/20261221T081552_581987Z_8a41f95ce1d4/physics.json) · [复跑](outputs/approach_bore/20261221T081553_565226Z_9e05af0e2d83/manifest.json) · [测试日志](outputs/viewer/t08_tests.log)

## T09　倒角孔与分段接缝

在项目根目录运行。第一条命令启动静态检查，后两条命令分别执行扫描和复跑。

```bash
./run_viewer.sh --chamfer
out=$(.venv/bin/python -m experiments.chamfer_scan)
.venv/bin/python -m experiments.chamfer_scan --config "$out/config.json"
```

**界面操作**　保持默认 X 偏移 +0.60 mm，依次点击“入口 0 mm”“斜面 0.95 mm”“直壁 1.2 mm”。入口处无接触，后两个位置出现接触。保持销位置不变，切换 32 或 64 段以及面中心或接缝。右侧虚线圈表示下方直孔的名义径向间隙。界面显示独立静态摆位，连续推进记录在实验输出中。

**几何**　[参数文件](configs/chamfer_scan.json) 沿用半径 5 mm 的三平移轴圆销和径向间隙 c = 0.5 mm 的直孔。孔口位于世界系 Z = 5 mm，内切半径 6.5 mm，斜面在 Z = 4 mm 处接入半径 5.5 mm 的直孔。每个角区使用一个十顶点凸楔块，直壁与斜面共边。相邻楔块的径向侧面相合。面中心对准偏移方向时，45° 斜面上理论首触深度为 1 mm + c − 偏心距。接缝方向用偏移在最近壁面法向上的投影代替偏心距。

**静态验收**　32 和 64 段分别测面中心与旋转半段的接缝，偏移取 0、0.8c、1.2c、2c，非零偏移各取八个方向。沿 1 mm 倒角每 0.01 mm 取样，另测入口上方、交界下方、直孔中部及出口。共 10,500 个位置，10,468 个判断通过，32 个几何相切位置仅记录原始结果。第一条接触记录受采样间隔和数值容差影响。同轴和 0.8c 全程无接触。1.2c 首触样本深度为 0.90 至 0.91 mm，2c 为 0.51 mm。

**连续接近**　使用 T06 运动模板，分别将初始位置和目标沿 +X 偏移相同距离。4 种工装各运行 4 条轨迹，积分步长 1 ms，指令周期 20 ms，共 35,216 行。下表为 +0.60 mm 偏移。首次反力在世界系的 X 分量均为负，Z 分量均为正。

| 分段及朝向 | 首触时刻 (s) | 首触深度 (mm) | 约束力模长峰值 (N) |
|---|---:|---:|---:|
| 32 面中心 | 1.043 | 0.90061 | 0.16465 |
| 32 接缝 | 1.044 | 0.90664 | 0.14488 |
| 64 面中心 | 1.043 | 0.90061 | 0.18654 |
| 64 接缝 | 1.044 | 0.90664 | 0.18471 |

验收范围是几何衔接与首次接触。力峰仍受分段影响，T13 需复查步长、接触点数量、峰值与冲量。约束力来自三平移轴模型，不能代替腕部六维载荷。实验没有运行主动纠偏策略。

[截面与俯视图](outputs/chamfer_scan/20261221T082112_769676Z_8a02244bbbd4/figures/chamfer.png) · [力曲线](outputs/chamfer_scan/20261221T082112_769676Z_8a02244bbbd4/figures/forces.png) · [静态表](outputs/chamfer_scan/20261221T082112_769676Z_8a02244bbbd4/fixture_scan.csv) · [连续推进](outputs/chamfer_scan/20261221T082112_769676Z_8a02244bbbd4/approach.csv) · [摘要](outputs/chamfer_scan/20261221T082112_769676Z_8a02244bbbd4/summary.json) · [复跑](outputs/chamfer_scan/20261221T082122_188211Z_5528336cedae/manifest.json) · [测试](outputs/viewer/t09_tests.log)

## T10–T12　逐点接触载荷与镜像验证

[操作手册第 10 页](docs/operation_manual.pdf) · [力矩计算](contact_sim/wrench.py) · [实验入口](experiments/wrench.py) · [测试日志](outputs/viewer/t12_tests.log)

```bash
.venv/bin/python -m unittest discover -s tests -p test_wrench.py -v
out=$(.venv/bin/python -m experiments.wrench)
cat "$out/summary.json"
./run_viewer.sh --chamfer
```

**T10**　10 mm 正 X 力臂施加 2 N 正 Y 力，原点处 Mz = +0.02 N·m，移至作用点后归零。对称两点反向力构成纯力偶，合力为零，Mz = +0.04 N·m，与参考点无关。

**T11**　仅取 peg 与 wall_* 的接触。用接触基矩阵的转置旋转力和局部力矩，按几何顺序统一为环境施于圆销。以圆销上端面中心 S 代替未标定腕部参考点，工具点 P 取下端面中心。两点均取本次求解对应的几何位姿。M_S = Σ[M_i + (p_i − S) × F_i]，M_P = M_S − (P − S) × ΣF_i。逐点直接对 P 求矩独立核对。三平移关节只用于核对力，不能验证旋转动力学。

[逐点表](outputs/wrench/20261221T111907_001832Z_1f8da024db42/wrench_points.csv) 的 normal_01 是 geom0 指向 geom1 的接触法向，w_local_m 是世界轴表示的接触点自身力矩。默认 condim 为 3，接触点自身没有独立扭矩，等效力矩来自力臂。[逐步表](outputs/wrench/20261221T111907_001832Z_1f8da024db42/wrench_sum.csv) 对应 5 条轨迹共 11,005 个状态，包含无接触行。w 和 t 分别对应世界系和任务系，resistance_n = −t_fz_n。最大合力误差 5.73 × 10⁻¹⁷ N 以内，销尖换点误差 4.35 × 10⁻¹⁹ N·m 以内。

**T12**　直孔同轴对照零接触。32 段倒角孔沿世界系 ±X、±Y 分别偏移 0.6 mm，四条轨迹均在 1.043 s 首触。每组 786 对共同接触样本，横向力反号、轴向阻力同向。[镜像叠图](outputs/wrench/20261221T111907_001832Z_1f8da024db42/figures/mirror.png) · [默认摘要](outputs/wrench/20261221T111907_001832Z_1f8da024db42/summary.json) · [复跑](outputs/wrench/20261221T111916_979801Z_269ab5baf4f7/manifest.json)

[原碰撞容差对照](outputs/wrench/20261221T111911_918285Z_3fd03b7da2aa/summary.json) 使用 1e-6。第 1937 步两个 X 方向均短暂向外，第 2022 步仅 +X 向外，镜像对同号。合力仍与求解器约束力一致。仅将本次动态实验的 ccd_tolerance 收紧至 1e-12 后这些反转消失。T06–T09 及静态界面沿用原设置。该对照提示结果对碰撞容差敏感，T13 需继续比较步长、分段和冲量。方向检查以 direction_passed 为准。

## T13　积分步长、孔壁与碰撞容差

[操作手册第 11 页](docs/operation_manual.pdf) · [扫描配置](configs/sensitivity.json) · [单次轨迹表](outputs/sensitivity/20261221T112316_482206Z_493a52ef9611/sensitivity.csv) · [单因素配对表](outputs/sensitivity/20261221T112316_482206Z_493a52ef9611/comparisons.csv) · [汇总](outputs/sensitivity/20261221T112316_482206Z_493a52ef9611/summary.json) · [对照图](docs/assets/t13.png) · [测试日志](outputs/viewer/t13_tests.log)

```bash
out=$(.venv/bin/python -m experiments.sensitivity)
cat "$out/summary.json"
.venv/bin/python -m experiments.sensitivity --config "$out/config.json" --workers 2
```

保持 T12 的 0.6 mm 偏移、四个世界轴方向、20 ms 位置指令周期和 2.2 s 轨迹。导纳关闭。5 个积分步长 × 2 种分段 × 面中心或接缝 × 2 个碰撞容差 × 4 个方向，共 160 条轨迹，2,182,400 个积分步。所有轨迹运行至规定时长。本阶段没有任务成功标签或候选动作排序，不能由终止原因相同推断策略表现相同。

**测量方法**　T12 已验证此三平移模型中仅有销壁接触约束。用三轴约束力模长取峰值，记录峰值所在时刻、深度、接触点数量及几何对。最大几何穿入量取所有接触中的最大负距离绝对值。轴向冲量按世界系 +Z 积分，内向冲量按初始偏移反方向投影后积分，单位 N·s。各物理步按 Euler 左端值计入，终点独立求解仅参与极值统计。力模长积分与矢量冲量分开保存。两种容差下的 1 ms、32 段、面中心四向结果均与 T12 逐步表重算的峰值及轴向冲量吻合，绝对误差小于 1e-12。

**筛查方法**　配对只改变一个因素，比较相邻设置。差值为当前值减参考值，参考分别取更小步长、64 段、接缝或更小碰撞容差。峰值相对差分母为参考力峰。参考值接近零时用 1e-10 N 绝对容差。开发排查线为 5% 和 0.05 mm。

| 改变因素 | 配对数 | 力峰差超过 5% | 最大终深差 |
|---|---:|---:|---:|
| 相邻步长 | 128 | 8 | 0.00730 mm |
| 32 与 64 段 | 80 | 80 | 0.02290 mm |
| 面中心与接缝 | 80 | 54 | 0.01754 mm |
| 碰撞容差 | 80 | 18 | 0.00866 mm |

**差异定位**　容差 1e-6 下有 77 个向外反力采样，1e-12 下为 0。后者的首触深度为 0.9001 至 0.9066 mm，峰值深度集中在 0.9903 至 1.0051 mm，接近斜面和直壁交界。轴向冲量范围 27.13 至 36.37 mN·s，向内冲量范围 17.64 至 17.92 mN·s。几何离散影响轴向载荷，终深一致不足以证明载荷收敛。

8 组步长超线都在 64 段面中心的 ±X 方向。以 +X、1e-12 为例，0.25、0.125、0.0625 ms 的力峰依次为 0.19893、0.18658、0.19892 N，对应峰值时 3、5、3 个接触点。峰值时刻在约 1.22 和 1.20 s 之间切换，提示不同接触组合下局部峰值交替成为全局最大值。仅凭采样不能确定单一成因。

[附加细化试验](outputs/sensitivity_refine/20261221T112450_136970Z_be17f7fab981/refine.csv) 将 64 段面中心、1e-12、±X 的步长从 0.0625 ms 再减半。力峰由 0.198920 N 变为 0.198929 N，轴向冲量由 36.222 变为 36.274 mN·s。这两档结果接近，尚不能据此排除几何离散影响。可在项目目录执行下列归档脚本复核。

```bash
dir=outputs/sensitivity_refine/20261221T112450_136970Z_be17f7fab981
PYTHONPATH=. .venv/bin/python "$dir/refine13.py"
```

**后续建议**　保留 T12 的 32 段和 1e-12 作为开发对照，导纳接入后先按 0.5 ms 调试，0.25 ms 复核，再交叉测试 64 段和接缝。联合比较进度、冲量和力峰。T13 未修改已有实验默认参数。

## T14　固定导纳控制器

控制器按任务系 X、Y 两个轴计算位置补偿，输出的 Z 补偿恒为零。实测力采用环境施于工具的符号，输入为实测力减参考力。轴向参考轨迹由外部给定。T14 以规定力脉冲验证控制器，T15 通过 MuJoCo 的逐步接触力验证闭环响应。[操作手册第 12 页](docs/operation_manual.pdf) · [控制器](contact_sim/admittance.py) · [离线实验配置](configs/admittance.json)

```bash
.venv/bin/python -m unittest discover -s tests -p test_admittance.py -v
out=$(.venv/bin/python -m experiments.admittance)
cat "$out/summary.json"
.venv/bin/python -m experiments.admittance --config "$out/config.json"
```

两轴采用相同的调试参数。期望 0.03 N 横向力产生 0.6 mm 静态偏移，得到 K = 50 N/m。取自然角频率 10 rad/s 和阻尼比 1，反算 M = 0.5 kg、D = 10 N·s/m。控制周期为 20 ms，每轴位移上限 1 mm、速度上限 5 mm/s。均为仿真验证设置。

每个控制周期用半隐式 Euler 更新，按速度、位移的顺序限幅。抵达位移边界时清零向外的速度，记录触限轴。反向速度可在下一个周期释放。速度触限标记对应限速前的计算值，位移触限标记对应本周期触及或尝试越过边界。使用零刚度时，撤力后速度衰减，偏移保留。配置校验采用未饱和线性更新的稳定性条件，每轴要求 2Δt·D/M + Δt²·K/M < 4。K = 0 时该条件约束速度模态。

| 默认力输入 | 1.2 s 加载结束 | 撤力 1.2 s 后 |
|---|---:|---:|
| +0.03 N，临界阻尼 | +0.599766 mm | +0.234 µm |
| +0.25 N，触发限幅 | +1.000000 mm | +0.390 µm |
| +0.00375 N，K = 0 | +0.438750 mm | +0.450000 mm，速度衰减至 2 × 10⁻¹⁴ mm/s 以下 |

限幅脉冲在 0.2 s 首次达到位移上限，触限时保存的外向速度为零，撤力后的第一个周期即离开边界。X、Y 两轴各自的正负脉冲偏移精确反号。0.03 N 线性响应与连续临界阻尼解析解相比，20 ms 离散步长下最大瞬态差为 0.039 mm。

[响应图](outputs/admittance/20261221T112817_031373Z_1e3abc2ccc44/figures/response.png) · [逐周期数据](outputs/admittance/20261221T112817_031373Z_1e3abc2ccc44/response.csv) · [汇总](outputs/admittance/20261221T112817_031373Z_1e3abc2ccc44/summary.json)

## T15　横向导纳的销孔闭环对照

[操作手册第 13 页](docs/operation_manual.pdf) · [实验配置](configs/closed_loop.json) · [实验入口](experiments/closed_loop.py) · [测试日志](outputs/viewer/t15_tests.log)

```bash
out=$(.venv/bin/python -m experiments.closed_loop)
cat "$out/summary.json"
.venv/bin/python -m experiments.closed_loop --config "$out/config.json" --workers 2
```

**反馈时序**　沿用 T12 已核对的三平移轴约束力，取前一完整 20 ms 周期内所有物理步的平均值，包括零接触样本。转到任务系后，T14 控制器以零参考力更新 X、Y 偏移。将偏移旋回世界系加到本周期名义指令，Z 轴执行原轨迹。初始补偿为零。终端样本只做正向求解。碰撞容差 1e-12，位置伺服和导纳增益分别沿用 T13、T14。

**配对设计**　世界系 ±X、±Y 各偏心 0.6 mm，使用 32 和 64 段倒角孔，分别对准面中心和接缝，步长 0.5 与 0.25 ms。32 组共 64 条轨迹。逐步核对时间、三轴参考、Z 指令，并核对首次接触时间和深度。关闭组逐条与 T13 对应工况的所有原有指标一致。侧向冲量使用侧向力模长的时间积分。默认运行中控制器触限周期数为零。

| 量 | 开启相对关闭的配对变化范围 |
|---|---|
| 侧向力峰值 | 下降 12.16% 至 24.92% |
| 侧向冲量 | 下降 72.45% 至 72.69% |
| 轴向阻力冲量 | 下降 37.54% 至 46.96% |
| 终深 | 增加 0.0389 至 0.0527 mm |
| 最终径向偏心 | 减少 1.59 至 4.68 µm |

开启后残余偏心 0.5010 至 0.5028 mm，接近直孔的 0.5 mm 径向间隙，实验主要观察到减载。步长减半时，开启组终深最大变化 0.091 µm，侧向冲量最大变化 0.00577 mN·s。两组的合力峰值步长对照均在 5% 排查线内。结论限于当前初始偏移、理想力反馈和固定姿态。图中展示 +X、32 段、面中心、0.5 ms 的代表轨迹。各组完整指标、控制更新行和步长复核表可在本次目录查看。

[代表轨迹](docs/assets/t15.png) · [配对表](outputs/closed_loop/20261221T113249_066791Z_6593351e4159/pairs.csv) · [步长对照](outputs/closed_loop/20261221T113249_066791Z_6593351e4159/steps.csv) · [汇总](outputs/closed_loop/20261221T113249_066791Z_6593351e4159/summary.json) · [复跑记录](outputs/closed_loop/20261221T113325_288287Z_81166c06637b/manifest.json)

## T16　跨模块快照恢复

```bash
.venv/bin/python -m experiments.snapshot_check
.venv/bin/python -m unittest discover -s tests -p test_snapshot.py -v
```

在 TrackingRun.samples 每次产出样本后调用 Snapshot.capture。样本代表本步求解，快照指向下一步。编译模型、MuJoCo 版本、积分状态、运动配置、导纳状态、周期内累计力及上一反馈随快照保存。步号确定参考轨迹、阶段、控制时钟和三轴外力序列索引。外力按世界系 N 给出，序列结束后补零。完成标志防止重复输出终端行。

restore 每次独立重建模型和随机流。历史、待发消息和计分可通过 records 保存 JSON 数据，实际传感器和计分逻辑留待对应阶段接入。恢复后由下一步求解刷新接触派生量。仅使用同版本环境的可信快照。

默认浅接触点 1.0665 s，周期内第 13 步完成后保存。与连续运行逐字段对照，余下 2268 行及终端积分状态一致。

[手册第 14 页](docs/operation_manual.pdf) · [快照模块](contact_sim/snapshot.py) · [验证入口](experiments/snapshot_check.py) · [结果](outputs/snapshot_check/20261221T113721_129787Z_e01f3f4aa773/summary.json) · [测试日志](outputs/viewer/t16_tests.log)

## T17　同一浅接触点的动作分支与顺序验证

```bash
.venv/bin/python -m experiments.replay
.venv/bin/python -m unittest discover -s tests -p test_replay.py -v
```

+X 偏置 0.6 mm，32 段面中心，无附加外扰。T16 的 1.0665 s 快照位于控制周期中途。A 按原轨迹推进，B 自 1.08 s 起沿世界系 −X 每 20 ms 累加 0.025 mm，五次后保持 0.125 mm（名义间隙的四分之一）。两路 Z 指令一致，横向导纳均开启。偏移由外部动作函数在指令更新时叠加，复用快照时需重新指定动作。

A、B 各自从初态连续运行作参照。按 ABA 和 BAB 恢复六次，每次 2268 行。逐行检查动作编号、终止、指令、接触和运动输出，以及积分结束时的 mjSTATE_INTEGRATION。状态最大绝对差按各分量原始单位取最大值，峰差为回放减参照的合力峰。六次均完全一致。首个不同指令与 X 反力在第 2160 步，X 位置与深度在第 2161 步分开。

从快照到终点，A 和 B 的侧向冲量分别为 4.775 和 0.535 mN·s，终深分别为 4.98477 和 4.99995 mm。仅为单个浅接触点的固定动作对照。T20 将扩展到多个快照和观测队列。

[手册第 15 页](docs/operation_manual.pdf) · [动作分支图](docs/assets/t17.png) · [实验程序](experiments/replay.py) · [逐分支复核](outputs/replay/20261221T114450_108036Z_44ba962908a4/replay_diff.csv) · [汇总](outputs/replay/20261221T114450_108036Z_44ba962908a4/summary.json) · [测试日志](outputs/viewer/t17_tests.log)

## T18　三路传感观测与延迟队列

```bash
.venv/bin/python -m experiments.sensors
.venv/bin/python -m unittest discover -s tests -p test_timing.py -v
```

默认实验对 T15 的 +X 轨迹做旁路采样，控制器仍使用原反馈。所有参数是调试假设，尚未经实机标定。以任务系表示，+Z 为插入方向。每条消息携带仿真时钟、序号、有效位和采样、接收步号。决策时只读已到达的测量，不插值。帧龄从采样时刻计算，skew_s 是三路最新样本间的最大时间差。最新有效帧超过 max_age_s 就停止提供该通道。腕力历史可覆盖更早的样本。

| 通道 | 采样周期 | 延迟 | 最新帧有效期 | 内容 |
|---|---:|---:|---:|---|
| vision | 40 ms | 30 ms | 80 ms | 相对销尖、单位轴、位置半宽、方向半角、四次模拟定位的均方根离散度 |
| wrist | 2 ms | 4 ms | 10 ms | 虚拟腕部 Fx、Fy、Fz、Mx、My、Mz，单位 N 与 N·m，保留最近 8 帧 |
| pose | 4 ms | 2 ms | 12 ms | 中心位置和速度、名义参考、上一条已发送指令、实际减参考 |

配置中 registration_m 是回合固定偏差。noise_std_m 是四次定位平均后的标准差，axis_noise_std_rad 是小角度扰动尺度。occluded_seq 为从零开始的遮挡序号，空列表关闭。腕力先加 bias 和 noise_std，再用 alpha 为当前样本权重进行指数平滑，设 1 关闭滤波。噪声由种子、通道和序号确定。姿态固定，位姿仅模拟采样与延迟。位姿和腕力的反馈延迟至少一个物理步，防止同一步刚求出的量回流。模式 waiting、expired、invalid、short_history 分别表示等待、过期、无有效帧和历史不足。

110 个决策时刻中，前两个等待视觉，三个视觉过期，其余 105 个三路齐备。接触快照包含队列、历史、滤波记忆与上次指令。恢复后 57 个决策时刻的观测逐项一致。

[操作手册第 16 页](docs/operation_manual.pdf) · [配置](configs/sensors.json) · [传感模块](contact_sim/sensors.py) · [观测图](docs/assets/t18.png) · [汇总](outputs/sensors/20261221T115037_106319Z_879f7edf7f64/summary.json) · [时序记录](outputs/sensors/20261221T115037_106319Z_879f7edf7f64/timing_audit.csv) · [测试日志](outputs/viewer/t18_tests.log)

## T19　时序与数据泄漏验证

```bash
.venv/bin/python -m unittest discover -s tests -p test_timing.py -v
out=$(.venv/bin/python -m experiments.timing)
cat "$out/summary.json"
cat "$out/comparisons.csv"
head -n 16 "$out/timing_audit.csv"
```

在 +X 浅接触轨迹的第 2120 步（1.060 s）求解前保存 before_decision.npz。每组单独恢复，和连续轨迹比较完整观测、三个测试特征和选择结果。腕力序号 521 至 528 进入历史，最后一帧恰在决策时到达。视觉 26 和腕力 529 已采样，分别到第 2140、2124 步才可用。

| 组别 | 操作 | 结果 |
|---|---|---|
| 原样恢复 | 按原指令求解 | 与连续轨迹一致，选 test_A |
| 8 组隔离检查 | 篡改在途帧、延迟、丢弃、追加未来样本、伪造提前到达、重复序号、同一步反馈、改变本步指令 | 观测、特征和选择均不变 |
| 3 组阳性对照 | 分别修改已到达的视觉 X、腕力 Fx 或位姿 X 误差 | 三次特征均改变，均改选 test_B |

测试选择器只读取观测。调试分数为 `tip_x_mm + mean_fx_mn / 10 + error_x_mm`，三项来自视觉销尖 X、腕力历史平均 Fx 和位姿 X 误差。分数非负时选 test_A，负时选 test_B。任何通道未齐备时不选。该规则仅检验输入隔离，正式候选筛选与排序留待 T26 以后验证。

模拟传感器在截断历史前检查时钟、序号和有效位。采样步须等于序号乘通道周期。重复帧保留首个有效到达，晚到帧按采样顺序归入窗口，缺帧不补值。最新帧超过有效期才将整路标为 expired。腕力和位姿禁止在采样步回流。跳步或重复调用物理回调会报错。

审计表以 case、channel、seq 定位消息。event 为 receive、decision 或 drop，分别表示到达、决策和主动丢弃。筛选 used_step 非空的行可核对实际使用的帧序号和时刻，reason 记录未使用原因。审计表包含未到帧的计划接收步号，仅供离线复核。复跑 `.venv/bin/python -m experiments.sensors` 可查整段轨迹。110 次观测与 T18 归档逐字节一致，1,086 条使用记录均满足采样步 ≤ 接收步 ≤ 使用步。原 T18 快照和新快照各恢复出 57 次一致观测。

[手册第 17 页](docs/operation_manual.pdf#page=17) · [验证入口](experiments/timing.py) · [时序测试](tests/test_timing.py) · [逐组对照](outputs/timing/20261221T120425_485474Z_7ae3cabe9ced/comparisons.csv) · [干预审计](outputs/timing/20261221T120425_485474Z_7ae3cabe9ced/timing_audit.csv) · [全程审计](outputs/sensors/20261221T120423_693619Z_c8bb96ec264d/timing_audit.csv) · [测试日志](outputs/viewer/t19_tests.log)

## T20　十个快照与审查复核

```bash
out=$(.venv/bin/python -m experiments.replay_suite)
cat "$out/summary.json"
src=outputs/closed_loop/20261221T113249_066791Z_6593351e4159
audit=$(.venv/bin/python -m experiments.review "$src" --legacy ../doosan_vf_admittance)
cat "$audit/depth_counts.csv"
```

在 Linux 项目根目录执行。没有旧工程时可省去 --legacy 及其路径。10 个快照分别执行 ABA、BAB，60 条恢复分支与从初态出发的对应参照完全一致。共比较 127440 行、3144 次决策，积分状态最大差和合力峰差均为零。32 段面中心基准另与 64 段、接缝和步长减半作单因素对照。当前 B 使用预设偏心方向，仅用于动作分支排错。

[操作手册第 18、19 页](docs/operation_manual.pdf#page=18) · [审查复核和 T32 判据](docs/review_t20.md) · [配置](configs/replay_suite.json) · [回放差异](outputs/replay_suite/20261221T124740_327654Z_bcd79803ade2/replay_diff.csv) · [敏感性](outputs/replay_suite/20261221T124740_327654Z_bcd79803ade2/sensitivity.csv) · [历史日志复核](outputs/review/20261221T124735_291390Z_07f0eb033810/hardware_log_audit.csv) · [测试日志](outputs/viewer/t20_tests.log)

## T21　三任务数据契约与分组隔离

在 Linux 项目根目录复核，命令及排错见[手册第 21 页](docs/operation_manual.pdf#page=21)。每次生成独立的 outputs/split 子目录。

```bash
out=$(.venv/bin/python -m experiments.split --config configs/split_v1.json)
.venv/bin/python -m experiments.validate_data --run "$out"
cat "$out/group_report.csv"
```

[校验报告](outputs/split/20261222T012321_809358Z_d4eec8c9dbc3/validation.json)覆盖一条旧插销仿真记录与两条手写样例。三个组均为 debug，跨用途共享实体为零。旧档缺少正式候选、分支收益与完整终点。T22 另行建立独立的拟合和校准来源。

## T21a　三任务决策接口

运行 `.venv/bin/python -m experiments.task_interfaces`，按[手册第 22 页](docs/operation_manual.pdf#page=22)查看结果。默认三条观测都因缺少模型退出。[离线测试替身](outputs/task_interfaces/20261222T014246_629381Z_decac6d14285/summary.json)演示候选筛选、排序和四步参考生成，独立评分样例单独保存。未执行物理动作。

## T21b　局部动作、坐标与换点

运行 `.venv/bin/python -m experiments.local_actions`，按[手册第 23 页](docs/operation_manual.pdf#page=23)复核。[离线报告](outputs/local_actions/20261222T015235_116773Z_bd84f53126a6/summary.json)覆盖三类任务的八个候选和四个预期拒绝。V1 只允许三平移，转动仅作数学核验。

## T22　插销先导轨迹与覆盖

运行 `.venv/bin/python -m experiments.peg_pilot --plan-only` 检查分组，再运行 `.venv/bin/python -m experiments.peg_pilot` 采集。详见[手册第 24 页](docs/operation_manual.pdf#page=24)。[轨迹清单](outputs/peg_pilot/20261222T015748_978028Z_fd5f5c00837b/trajectory_manifest.csv)包含 60 个拟合、21 个校准及 21 个验证仿真家族。[覆盖表](outputs/peg_pilot/20261222T015748_978028Z_fd5f5c00837b/coverage.csv)保留空区间。重复运行不增加独立样本数。

## T23　插销局部载荷辨识

运行 `.venv/bin/python -m experiments.identify`，按[手册第 25 页](docs/operation_manual.pdf#page=25)核验。[冻结模型与验证摘要](outputs/identify/20261222T020544_893240Z_de02716932aa/summary.json)覆盖三种模式、五个时点。孔口优于保持当前腕力均值，孔内弱于该基线。未校准，不用于动作放行。

## T23a　物理尺度与实机可观测性

按[手册第 26 页](docs/operation_manual.pdf#page=26)运行 `.venv/bin/python -m experiments.scale_audit` 及反序与细步长复查。原参数孔内终点力对步长敏感。[诊断图](docs/assets/t23a_grid.png)比较单点和 20 ms 均值。[执行记录](docs/route_b_execution.md)列出扩展采集和独立验证条件。全部参数仅供仿真诊断。

## T22a　插销扩展采集与双标签

运行 `.venv/bin/python -m experiments.peg_dual --plan-only` 复核独立来源。[手册第 27 页](docs/operation_manual.pdf#page=27)提供采集、续采和归档复核命令。[新归档](outputs/peg_dual/20261222T022728_358746Z_160ee1353a85/summary.json)含 189 个独立家族，四套参数和两种步长产生 1512 条轨迹。后续保留瞬时和窗口标签，同时检查峰值及冲量。

## T23b　多尺度载荷辨识与窗口对照

运行 `.venv/bin/python -m experiments.identify_dual`，按[手册第 28 页](docs/operation_manual.pdf#page=28)核验。原参数孔内前 40 ms 和轴向力矩仍有失效。[适用范围](configs/t24_scope.json)仅用于离线诊断。

## T24　独立家族残差校准

在项目根目录运行，需保留 T22、T22a、T23b 归档。复现同一批家族不增加样本数。

```bash
data=$(.venv/bin/python -m experiments.calibration_data)
.venv/bin/python -m experiments.calibrate "$data"
```

[诊断报告](docs/calibration.md) · [操作手册第 29 页](docs/operation_manual.pdf#page=29)。孔内仅残差时五点联合覆盖 30/35，逐步峰值通过 17/35。结果限仿真诊断，未开放动作。

## T25　误差盒、方向锥与容限下界

在项目根目录运行 `.venv/bin/python -m experiments.envelope`。按[手册第 30 页](docs/operation_manual.pdf#page=30)复现并定位首个超限时点。[离线报告](docs/envelope.md)列出六项约束和证据范围。[候选表](outputs/envelope/20261222T025818_220527Z_7e9d34d3ccac/candidates.csv)与[逐时点包络](outputs/envelope/20261222T025818_220527Z_7e9d34d3ccac/bounds.csv)覆盖 105 个已有家族。示例限值下孔内 183/245 个候选通过倍率 1 的数学检查，全部动作仍禁止放行。

## T25a　解析包络与适用条件复核

运行 `.venv/bin/python -m experiments.envelope_check`，按[手册第 31 页](docs/operation_manual.pdf#page=31)检查三张表和[摘要](outputs/envelope_check/20261222T062330_544827Z_b5c7c9b6500a/summary.json)。V3 无量纲回归通过，采样没有发现超容差越界。四个假设外反例和 071 漏峰案例均保留，动作放行关闭。

## T25c　插销组合动作适用域

运行 `.venv/bin/python -m experiments.action_domain --plan-only` 预检，按[手册第 32 页](docs/operation_manual.pdf#page=32)运行新验证分支。[逐动作表](outputs/action_domain/20261222T063738_424316Z_9d2cce75d83d/action_domain.csv)列出历史支持、域外原因与配对误差。仅两项匹配原单轴动作，全部保持离线诊断。

## T24a　分段均值与物理步峰值校准

按[手册第 33 页](docs/operation_manual.pdf#page=33)复核已有归档或完整复跑。[采样协议](docs/peak_protocol.md)及[独立诊断](docs/peak_audit.md)分开列出六项单侧覆盖、联合覆盖与筛选代价。孔内全菜单联合覆盖提高至 13/21，示例限值下误拒增至 86/307。动作放行保持关闭。

## T24b　几何误差与残差分解

在项目根目录运行 `.venv/bin/python -m experiments.error_budget`，按[手册第 34 页](docs/operation_manual.pdf#page=34)查看[五项对照](outputs/error_budget/20261222T064852_893406Z_62cce32ff1b3/error_budget.csv)。孔内条件残差方案增加 20 次误拒，动作放行保持关闭。

## T25b · 同状态动作差校准

[手册第 35 页](docs/operation_manual.pdf#page=35) · [R2 复盘及校准图](docs/reviews/20261222_R2_v1.md) · [分模式结果](outputs/pair_resolution/20261222T065341_816633Z_27c29853a191/by_mode.csv)

运行 `.venv/bin/python -m experiments.pair_resolution` 复算 42 个家族的 2310 对弯矩峰值差。配对界孔口判定 230 对，孔内判定 88 对、错序 2 对。原域内 42 对全部未判。[T32a 复测](docs/reviews/20261222_T32a_v1.md)记录 757/9240 次弯矩反转，动作放行保持关闭。

## T26 · 三任务候选生成与离线筛选

[手册第 36 页](docs/operation_manual.pdf#page=36) · [筛选报告](docs/candidates.md) · [逐项拒绝明细](outputs/candidates/20261222T070250_501919Z_c877691e695f/candidates.csv)

运行 `.venv/bin/python -m experiments.candidates`。插销 42 个状态中 34 个保留推进与回退，8 个空集。曲面与就位缺少模型，均退出。仅生成离线记录，动作放行关闭。

## T27 · B1、B2 与几何基线 G

[手册第 37 页](docs/operation_manual.pdf#page=37) · [实验报告](docs/baselines.md) · [逐状态对照](outputs/baselines/20261222T070915_443252Z_010a43463083/states.csv)

运行 `.venv/bin/python -m experiments.baselines`。冻结 analytic_v1 评分。B2 比 B1 多 8 个孔内空集，B2 与 G 在其余 34 个状态同序。仅作离线机制对照。

## T28 · 常规法与短时前瞻

[手册第 38 页](docs/operation_manual.pdf#page=38) · [方法卡与外部对照](docs/baseline_card.md) · [运行摘要](outputs/lookahead/20261222T071455_103965Z_2e65d44bad61/summary.json)

运行 `.venv/bin/python -m experiments.lookahead`。两段前瞻在 34 个双项状态与 B2 同选，另 8 个空集。B0 单独记录参考增量。仅做离线预测，动作放行关闭。

## T29 · 同状态仿真分支与 B2 续行

[手册第 39 页](docs/operation_manual.pdf#page=39) · [实验报告](docs/branch.md) · [逐分支差值](outputs/branch/20261222T072050_408189Z_5cc1c95a128a/branches.csv)

运行 `.venv/bin/python -m experiments.branch --pilot` 试跑。全量 42 个家族、340 条分支，复测出现一次第三段弯矩超限。仅仿真，禁止放行。

## T30 · 插销进度、收益和事件标签

[手册第 40 页](docs/operation_manual.pdf#page=40) · [计分协议与结果](docs/labels.md) · [逐分支标签](outputs/labels/20261222T072734_473542Z_aa2ede3745a8/labels.csv)

运行 `.venv/bin/python -m experiments.labels`。340 条诊断标签中，首动作回退相对 B2 的收益均为负。共同扰动与复测分列，未进行训练或实际放行。

## T30a · 三任务有效进度与独立终点

[手册第 41 页](docs/operation_manual.pdf#page=41) · [评分契约](docs/endpoints.md) · [R3 复盘](docs/reviews/20261222_R3_v1.md)

运行 `.venv/bin/python -m experiments.endpoints`。340 条插销分支的进度与完成位复核一致。10 条新增异常标记来自同一分叉前家族。曲面和就位目前只验证构造样例。

## T31 · 三类动作前信息匹配

[手册第 42 页](docs/operation_manual.pdf#page=42) · [匹配报告](docs/matching.md) · [成功配对](outputs/matching/20261222T074058_219456Z_6015a8ac95cb/matched_pairs.csv) · [未匹配原因](outputs/matching/20261222T074058_219456Z_6015a8ac95cb/unmatched.csv)

运行 `.venv/bin/python -m experiments.matching`。先冻结开发容差，再采集 60 个诊断快照。通过 12/30 对，历史仅 1 对，不能据此判断学习价值。
