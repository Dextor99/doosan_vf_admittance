# Sprint 1 详细执行方案（Linux 端 Codex 执行指令书）

> **分工协作模式**：
> - **方案设计与验收端（Gemini）**：负责研究思路、数学理论框架、实验设计、数据验收与论文凝练。
> - **执行与实现端（Ubuntu Linux · Codex）**：拉取本文件并严格按规格实现代码、运行仿真/硬件采集、生成结构化日志与报告，推送回 GitHub 供验收。
> - **参考基线**：`main` 分支 `8fde9e2`（含 D11 `ce8ce70`、D12 `0a19ead`、D13 `e7850cb`、D14/D15 `afa7669`）。
> - **配套理论文档**：同目录 [`theory_framework.md`](theory_framework.md)、[`final_consensus_plan.md`](final_consensus_plan.md)。

---

## 0. 全局执行纪律（Codex 必须严格遵守）

1. **暂停原 V70 D16+ 大规模实验**：本阶段**不执行**原 V70 的 3600 回合正式留出与 5 工件排期，**不修改**既有 `docs/V70/`、`policy/`、`assembly_lab/`、`contact_sim/` 的原有接口与测试逻辑（确保既有 596 项工程回归继续 100% 通过）。
2. **统一隔离输出路径**：
   - 所有新增代码统一放在：`doosan_contact_learning/Gemini/sprint1/src/`
   - 所有新增单元测试放在：`doosan_contact_learning/Gemini/sprint1/tests/`
   - 所有实验结果与日志放在：`doosan_contact_learning/Gemini/sprint1/results/<任务编号>/`（如 `results/A1/`、`results/A2/`、`results/A3/`、`results/A4/`、`results/B_hardware/`）
3. **本阶段暂停文档膨胀**：Sprint 1 探索期间**不更新** `docs/operation_manual.md` 和 `docs/operation_manual.pdf`，也**不新增** Qt/GUI 界面；待 Sprint 1 验收通过并冻结结论后再统一归档手册。
4. **Git 体积控制（重要）**：推送回 GitHub 时，**禁止提交大体积原始轨迹压缩包（如数十 MB 的 `.npz` / `.zip`）**。原始大轨迹可留存在 Ubuntu 本机 `outputs/gemini_sprint1/`，推送到 `Gemini/sprint1/results/<任务编号>/` 的文件仅保留：
   - `summary.csv`（核心逐条统计表）
   - `metrics.json`（汇总指标与关键分位数）
   - `figures/*.png`（关键可视化图）
   - `tests.log`（自动化测试与反泄漏检查日志）
   - `REPORT.md`（结构化实验总结，**必须如实列出全部负结果、失败反例与限制，禁止只报喜**）
   单个任务推送目录总大小控制在 **5 MB 以内**，保证跨机 Git 同步快速稳定。
5. **严格反数据泄漏红线**：
   - 所有在线决策算法只能读取决策时刻之前已到达的观测与已知标定误差界，**严禁**将仿真真值（真实初始偏移、真实接触身份标签、底板法向力）送入策略或用来反推在线参数；
   - 仿真真值仅允许用于：① 生成带噪观测；② 事后独立评分与理论界核验。

---

## 1. 仿真执行任务（S1-A1 至 S1-A4，按顺序推进，每完成一项即可独立提交推送）

### 任务 S1-A1（P0）：柔顺捕获机理分离与双指标重评实验

**科学目标**  
彻底查清此前 `height/flat` 中 23 例 `rim`（目标余量 `-1.525 ~ +0.027 mm`）以及 D12 中 18 例贴底 `timeout`（中心高度 `20 ± 0.002 mm`）究竟由哪些物理因素主导，明确**真实柔顺捕获域 $\mathcal{F}_{\text{comp}}(c, \mu, K_{xy}, w_{\text{ch}}, m)$** 的构成，避免把 MuJoCo 数值柔性或倒角误当作统一捕获半径。

**实验设计规格**
1. **底层物理扩展（不改原 `assembly_lab/physics.py`）**：
   - 在 `Gemini/sprint1/src/compliant_sim.py` 中继承或封装 `assembly_lab.physics.Simulation` 与 `Servo`，支持**各向异性伺服刚度**（独立设置横向刚度 $K_{xy}$ 与轴向刚度 $K_z$，旋转刚度 $K_r$ 保持可调），并额外实现一个**显式横向导纳模式**（每 10 ms 周期按延迟力反馈 $\tilde{f}_{xy}$ 更新横向参考偏移 $M_a\ddot{\delta}+D_a\dot{\delta}+K_a\delta = \tilde{f}_{xy}$，用于对照纯位置弹簧伺服）。
2. **因子扫描矩阵**（固定 D 形件 + V2 夹具，统一启用高位调平 `align_flat=True`，固定典型柱高 `H=30 mm`，选取跨越正负 `target_gap` 的可控初姿网格）：
   - **目标残差梯度**：
     - 组 1（纯平移偏移误差，偏航对齐 $0^\circ$）：沿主轴与斜向（$0^\circ, 45^\circ$）令目标平面余量 `target_gap` 均匀覆盖 `[+1.0, +0.3, 0.0, -0.3, -0.6, -0.9, -1.2, -1.5, -2.0, -2.5] mm`（共 10 档 × 2 方向 = 20 个初姿）；
     - 组 2（纯偏航超限，中心对齐）：偏航角覆盖 `[3.0°, 4.0°, 4.5°, 5.0°, 5.5°, 6.0°, 7.0°]`（检验“横向柔顺不能挽救纯偏航超限”的理论推论！）。
   - **物理因素扫描**：
     - 倒角宽度 $w_{\text{ch}} \in \{0.0,\; 1.0,\; 2.0\}\text{ mm}$（同步调外槽倒角与柱顶倒角，并做 1 组“仅柱倒角 vs 仅槽倒角”对照）；
     - 横向柔顺模式：$K_{xy} \in \{4.0\text{ (原刚性)},\; 1.0,\; 0.3\}\text{ N/mm}$（保持 $K_z = 4.0\text{ N/mm}$），另加 1 组显式横向导纳 `admittance_xy`（$M_a=1.0\text{ kg}, D_a=80\text{ N}\cdot\text{s/m}, K_a=0\text{ N/m}$）；
     - 摩擦系数 $\mu \in \{0.05,\; 0.18,\; 0.30\}$；
     - **数值柔性核查对照**：在典型工况下对比 `contact_ms = 3.0` 与 `contact_ms = 1.0`（分离 MuJoCo 接触时间常数引入的数值柔性）。
3. **强制双指标评价体系**（所有后续任务统一沿用）：
   - `strict_ok`（布尔）：满足原 `evaluate()` 全部条件（有底板支承、滑移 ≤ 1 mm、深度差 ≤ 1 mm、外槽与内孔余量均 $\ge 0.1\text{ mm}$、无过载超时）；
   - `physically_seated`（布尔）：满足底板支承、滑移 ≤ 1 mm、深度差 ≤ 1 mm、且释放前无过载/超时（即真实落座并稳定释放，不要求额外的 0.1 mm 无接触余量）；
   - 同时逐行记录：`min_outer_margin_mm`、`min_post_margin_mm`、`release_lat_force_N`（释放前横向挤压合力）、`peak_force_N`、`peak_moment_Nm`、`final_z_mm`、`reason`。

**验收产出（`Gemini/sprint1/results/A1/`）**
- `summary.csv`、`metrics.json`、`tests.log`、`REPORT.md`
- `figures/capture_vs_gap.png`（横轴 `target_gap_mm`，纵轴 `strict_ok` 与 `physically_seated` 比例及 `peak_force_N`，按 $w_{\text{ch}}$、$K_{xy}$/导纳、$\mu$ 分曲线展示）
- `figures/yaw_vs_compliance.png`（验证偏航超限时柔顺能否挽救）

**核心验收问题**
1. D12 中 18 次贴底 `timeout` 与 `height` 中 23 次 `rim`，换用低横向刚度或显式横向导纳后是否转化为无挤压稳定落座？
2. 真实物理捕获边界随 $(w_{\text{ch}}, K_{xy}, \mu)$ 如何定量移动？`contact_ms = 1.0` 与 `3.0` 的差异有多大？
3. 纯偏航超过直壁极限时，横向柔顺是否确实无法挽救（验证定理 2 核心推论）？

---

### 任务 S1-A2（P0）：内孔与非圆外轮廓约束解耦 + 跨工件验证

**科学目标**  
解决此前 47/50 失败被中心圆孔径向约束主导的问题，并在同步放开纠偏行程（避免行程截断混杂）的条件下，检验**去掉中心柱后，纯非圆外轮廓与偏航耦合是否仍能产生清晰的视觉-力觉互补区域（相区 IV）**，同时在全新工件（切角矩形）上验证跨几何通用性。

**实验设计规格**
1. **4 套解耦几何配置**（全部基于 `assembly_lab` 原生 6-DOF 仿真，统一调平 + 采用 A1 验证最稳健的柔顺执行参数）：
   - `G1_post_only`：仅有底板 + 中心导向柱（去掉外槽框），径向间隙扫描 $c_{\text{in}} \in \{3.0,\; 1.0,\; 0.5\}\text{ mm}$（作为圆形余弦解析界的严格对照）；
   - `G2_d_outer_only`：**去除中心柱的纯 D 形外轮廓**，外槽单边间隙扫描 $c_{\text{out}} \in \{3.0,\; 1.2,\; 0.6\}\text{ mm}$；
   - `G3_d_asymmetric_gap`：D 形外轮廓 + 中心柱，测试「内松外紧」（$c_{\text{in}}=3.0\text{ mm},\; c_{\text{out}}=0.8\text{ mm}$）与「双紧」（$c_{\text{in}}=0.8\text{ mm},\; c_{\text{out}}=0.8\text{ mm}$）；
   - `G4_cut_rect`：**全新切角矩形工件**（长 60 mm × 宽 36 mm × 高 40 mm，右上角切 10 mm × 10 mm 45° 斜角保证方向唯一），外槽单边间隙 $c_{\text{out}} \in \{1.2,\; 0.6\}\text{ mm}$。
2. **动作预算与误差生成（彻底解除 4 mm 行程截断限制）**：
   - 单步最大横向纠偏行程放宽至 $s_{\max} = 8.0\text{ mm}$，偏航纠偏范围 $|\phi| \le 10^\circ$；
   - 每套几何配置生成 **32 个独立分层随机初姿**（初始横向偏移 $r \in [1.5, 6.0]\text{ mm}$ 均匀覆盖全方向，初始偏航 $\theta \in [-6^\circ, +6^\circ]$，初始微倾角 $\alpha, \beta \in [-0.5^\circ, +0.5^\circ]$）；
   - 合成视觉观测误差（模拟真实眼在手上遮挡/低精度）：位置误差连续分布 $\epsilon_{p,V} \in [0.5, 4.0]\text{ mm}$，偏航误差 $\epsilon_{\theta,V} \in [-3^\circ, +3^\circ]$；力觉叠加与真实 XJC 标定同量级的相关噪声（$\sigma_f = 0.08\text{ N}, \sigma_\tau = 0.004\text{ N}\cdot\text{m}$ + 缓慢漂移）。
3. **同前提 4 组基线对比**（共用相同探触前缀、调平、柔顺执行、动作预算和保护）：
   - `M1_vision_only`：仅使用视觉位姿目标（平移 + 偏航）；
   - `M2_wrench_pure`：严格仅用力觉探触反演平移方向（**不使用视觉偏航**，偏航纠偏置零，明确标注为纯力觉对照）；
   - `M3_wrench_vis_yaw`：力觉反演平移方向 + 视觉偏航（对应此前 `槽口检查/首触方向` 的实际信息权限）；
   - `M4_oracle_select`：事后从 `M1 / M2 / M3` 中选优（仅作互补空间上限诊断，标明非在线策略）。

**验收产出（`Gemini/sprint1/results/A2/`）**
- `summary.csv`、`complementarity_2x2.csv`（每种几何及每档间隙下 `M1` vs `M2`、`M1` vs `M3` 的 2×2 配对成功四格表与互补净空间）
- `metrics.json`、`tests.log`、`REPORT.md`
- `figures/decoupling_complementarity.png`（4 种几何 × 间隙档位下各基线成功率与相区分布对比图）

**核心验收问题**
1. 去掉中心柱后（`G2_d_outer_only` 与 `G4_cut_rect`），在 $c_{\text{out}} = 0.6\text{–}1.2\text{ mm}$ 紧公差下是否清晰出现**高比例的视觉-力觉互补区**（`M1` 失败且 `M2/M3` 成功，以及 `M2/M3` 失败且 `M1` 成功）？
2. 在哪些工况下“纯力觉（无视觉偏航）会因非圆轮廓偏航超限而失败，而视觉提供的偏航信息 + 力觉提供的平移信息形成不可替代的互补”？

---

### 任务 S1-A3（P1）：定理 1（物理力矩反演误差上界与非圆几何偏角）离线核验

**科学目标**  
用已有 D12 真实物理接触窗口与 A2 新非圆外轮廓接触窗口，检验 [`theory_framework.md`](theory_framework.md)（V1.1 修订版）**定理 1** 的保守反演公式：
$$\hat{r}_\perp^{(m)}(\tilde{w}) = \frac{1}{\tilde{f}_z}\left(\begin{bmatrix}-\tilde{\tau}_y \\ \tilde{\tau}_x\end{bmatrix} + \hat{z}_m \tilde{f}_\perp\right), \qquad \rho_m(\tilde{w}) = \frac{\epsilon_\tau + (|\hat{z}_m| + R_{\max,m})\epsilon_f + \delta z_m(\|\tilde{f}_\perp\|_2 + \epsilon_f)}{\tilde{f}_z}$$
核查它能否**不靠人为手调 `25°/15°` 阈值**覆盖真实反演误差，同时**严格区分**“反演接触点方位误差”与“真实纠偏方向误差”（D12 评估的是后者，在非圆工件上两者之间存在固有几何偏角 $\Delta\varphi_{\text{geom}}$）。

**实验设计规格**
1. **数据集 1（直接复用，禁止重造）**：读取 `docs/V70/work/signature/windows.npz` 与 `windows.csv`（96 个 D 件前缀，含水平组与倾斜组）。
   - **强制拆分两个误差指标**：
     - 指标 ① **接触点反演误差**：$\|\hat{r}_\perp^{(m)} - r_{\perp,\text{true}}\|_2$（mm）与接触点方位角误差 $|\hat{\varphi}_{c,m} - \varphi_{c,\text{true}}|$（°），直接对照定理 1 的保守上界 $\rho_m(\tilde{w})$ 与 $\alpha_m(\tilde{w})$；
     - 指标 ② **纠偏方向误差**：$|\hat{\varphi}_{c,m} - \varphi_{\text{corr,true}}|$（°），并单独算出非圆/多点接触引入的几何映射偏角 $\Delta\varphi_{\text{geom}} = \operatorname{wrap}(\varphi_{c,\text{true}} - \varphi_{\text{corr,true}})$。
   - 分别计算无倾角高度不确定度（$\delta z_m = 0$）与计入倾角引起的高度漂移 $\delta z_m = R_{\max,m}\sin\epsilon_\psi$ 后的覆盖率。
   - **逐条误差分解**：对倾斜组偏差最大的 5 个案例（含 `35.72°` 案例），拆解误差来源——① 倾角引起的力臂高度变化 $\Delta r_z$、② 侧向摩擦力 $f_\perp$、③ 多点同时接触、④ 接触点到纠偏方向的几何偏角 $\Delta\varphi_{\text{geom}}$、⑤ 传感器噪声。
2. **数据集 2（来自 A2）**：对 `G2_d_outer_only`（外槽口接触）和 `G4_cut_rect`（切角矩形外槽口接触）的探触首触窗口，分别报告上述两项指标及由接触边界反投影状态空间得到的力觉相容集覆盖率；检查双模式可分离充分条件的命中率（注意：包络重叠记为“保守判据未分离”，不标为“物理不可分”）。
3. **对比基准**：将定理 1 自适应物理角界 $\alpha_m(\tilde{w})$ 与固定阈值 `15°`、`25°`、`35°` 对比「真值覆盖率」与「平均相容扇区宽度」。

**验收产出（`Gemini/sprint1/results/A3/`）**
- `inversion_audit.csv`（必须同时含 `contact_point_err_mm`、`contact_azimuth_err_deg`、`geom_offset_deg`、`correction_dir_err_deg`、`rho_bound_mm`、`alpha_bound_deg`、`covered_contact`）
- `error_decomposition.csv`、`coverage_comparison.csv`、`metrics.json`、`tests.log`、`REPORT.md`
- `figures/bearing_error_envelope.png`（分别绘制接触点方位误差 vs 定理 1 上界包络，以及几何偏角 $\Delta\varphi_{\text{geom}}$ 分布）

---

### 任务 S1-A4（P1）：连续视觉-力觉联合相容集 + 低维凸优化求解验证

**科学目标**  
打破 D11（纯视觉连续圆盘 `0/48`）与 D13（屏蔽新帧时刚性连续约束 `0/48`）的僵局，验证：**在固定接触模式与离散偏航网格上，用“连续视觉椭球 $\cap$ 定理 1 连续力觉相容集” + 低维凸优化（SOCP/LP，并结合 A1 实测标定的柔顺捕获裕度）**，能否在不泄漏真值的前提下，**在线稳定超越全部强基线**，并实测求解耗时。

**实验设计规格**
1. **核心求解器实现（`Gemini/sprint1/src/continuous_fusion.py`）**：
   - 输入：视觉连续误差椭球 $\mathcal{X}_V = (\hat{t}_V, \epsilon_{t,V}, \hat{\theta}_V, \epsilon_{\theta,V})$ + 探触力觉观测 $\tilde{w}$ 经定理 1 构造的各相容模式集合 $\mathcal{X}_{F,m}(\tilde{w})$（$m \in \mathcal{M}_{\text{cons}}$）。
   - **安全原则（吸收复审意见）**：当存在多个无法区分的相容接触模式时，**严禁只挑最有利模式**，必须在所有相容模式交集对应的联合不确定性集合上求共同可行动作 $u \in \bigcap_{m\in\mathcal{M}_{\text{cons}}} \mathcal{U}_m$。
   - **两种凸求解器模式对比**：
     - `F1_rigid_socp`：刚体 0.1 mm 裕度连续凸求解（对比 D11/D13 的刚性约束 `C`）；
     - `F2_compliant_socp`：计入 A1 标定的柔顺捕获裕度（按平移/偏航解耦，严格遵守“偏航必须直壁可行、柔顺只作用于平移捕获”的定理 2 结构）的连续凸求解。
   - 若连续联合集仍无共同安全解（落入相区 V），显式记录为 `abstain_phase_V` 并同时输出一个可比照的“降级回退执行（如安全置信度加权目标）”以便完整对比，**不得隐藏退出率**。
2. **两大验证测试集**：
   - **测试集 1（D13 遮挡/无新帧复测）**：直接复用 D13（`docs/V70/work/ablation/`）的 48 个共同接触前缀在**「屏蔽新帧」**条件下的观测（此前 `A = 36/48`、`C = 0/48`）；
   - **测试集 2（A2 非圆紧公差测试）**：在 A2 的 `G2_d_outer_only`（$c=0.8\text{–}1.2\text{ mm}$）和 `G4_cut_rect`（$c=0.8\text{–}1.2\text{ mm}$）上运行完整闭环仿真对比。
3. **必须包含的 6 组公平对照**（共享前缀、调平、柔顺执行、动作预算、保护）：
   - `vision_only`、`first_contact_bearing`（标明是否用视觉偏航）、`fixed_weight_fusion`（视觉与力觉固定权重加权）、`adaptive_conf_fusion`（按视觉半径与力觉角界反比加权）、`F1_rigid_socp`、`F2_compliant_socp`。
4. **耗时与精度基准**：对所有决策记录求解耗时（P50 / P95 / P99 / Max，单位 ms），记录错误放行率、过度保守退出率、双指标成功率、峰值力/矩与装配耗时。

**验收产出（`Gemini/sprint1/results/A4/`）**
- `summary.csv`、`pairs.csv`、`timing.json`、`metrics.json`、`tests.log`、`REPORT.md`
- `figures/fusion_comparison.png`（6 方法在 D13 屏蔽新帧与 A2 非圆件上的双指标对比 + 求解耗时箱线图）

---

## 2. 硬件摸底执行规范（S1-B1 至 S1-B6，Ubuntu 硬件机并行准备）

> **安全总红线（不可违背）**：
> - 执行任何运动前须按 Doosan 官方安全手册完成完整工作站风险评估并核查控制柜安全监控配置；
> - Codex **不得**在无人确认下直接触发真实机械臂自动运动；所有硬件脚本必须提供 `--dry-run` / `--monitor` 只读模式，运动模式必须打印完整路径与限值并等待操作人员显式回车确认；
> - 脚本默认软件合力保护阈值可先设为 **10–15 N 作为待现场风险评估核定的初始建议值**（禁止沿用旧 X 程序默认 200 N），并必须明确记录“触发停止时的软件阈值”与“完全停稳前的实际峰值力”（两者并不相等）；运动速度上限 ≤ **20 mm/s**（轻触测试 ≤ **5 mm/s**）；
> - 严禁刻意制造硬碰撞或过载来测试极限。

请 Codex 在 `doosan_contact_learning/Gemini/sprint1/hardware/` 下编写轻量化采集与分析脚本（复用 `legacy-baseline/doosan_ft_calibration_cpp` 既有二进制或独立 Python/C++ 解析器），并在操作人员完成实测后将脱敏摘要输出到 `Gemini/sprint1/results/B_hardware/`：

| 编号 | 脚本/工具目标 | 采集协议 | 必须输出的标准字段（写入 `hardware_summary.json` + 对应 CSV） |
|---|---|---|---|
| **B1** | `b1_xjc_noise.py` | 静止 60 s + 低速空载往返（10–20 mm/s）60 s，核对轴序与正负号 | 静止与运动两档的 6 轴均值、STD、P99 峰峰值、60 s 零漂，导出实测 $(\epsilon_f, \epsilon_\tau)$ |
| **B2** | `b2_doosan_latency.py` | 无接触低速小幅步进/正弦（行程 ≤ 20 mm，速 ≤ 20 mm/s） | 实际控制周期均值/P99 抖动（ms）、指令到实际运动端到端延迟 $\tau$（ms）、跟踪误差峰值 $\epsilon_{\text{track}}$（mm） |
| **B3** | `b3_d435i_error.py` | 眼在手上在工作高度（150–300 mm）对固定基准槽块多姿态拍 20–30 帧，比对精密微动真值 | 平移误差分布 $(\epsilon_{x,V}, \epsilon_{y,V})$、偏航误差界 $\epsilon_{\theta,V}$、端到端帧龄（ms）、遮挡临界高度 |
| **B4** | `b4_grasp_level.py` | 反复重夹工件 15 次 + 执行高位调平，记录实测偏心与倾角 | 重复夹持偏心 $\epsilon_{\text{grasp},p}$、偏航 $\epsilon_{\text{grasp},\theta}$、调平后残余倾角 $\epsilon_\psi$ |
| **B5** | `b5_geometry_friction.py` | 录入实体工件/夹具卡尺实测尺寸与简易斜坡静摩擦角测量 | 实测单边间隙 $c_{\text{meas}}$、倒角尺寸、静摩擦系数 $\mu_{\text{meas}}$ 区间 |
| **B6** | `b6_light_touch.py` | 速度 ≤ 5 mm/s、力限 10 N，在已知偏移（+2 / +4 mm）下分别轻触槽口与柱顶，接触即停退回，各 5 次 | 原始 6D 力螺旋与位姿录波摘要、按定理 1 反演的接触位置误差与方位角误差、**是否存在 50 Hz 接触弹跳/振颤现象（决定后续是否启用定理 3）** |

---

## 3. Codex 交付清单与推送流程（供 Gemini 验收）

每完成一个子任务（推荐按 `S1-A1` → `S1-A2` → `S1-A3` → `S1-A4` 与 `S1-B` 的顺序逐个交付，不必等全部做完才推）：

1. **运行单元测试与既有回归**：
   ```bash
   .venv/bin/python -m unittest discover -s Gemini/sprint1/tests -v
   .venv/bin/python -m unittest discover -s tests -p 'test_v70*.py' -v
   ```
2. **撰写该任务的 `REPORT.md`**，必须按以下固定 5 节组织，方便大脑快速验收：
   - `1. 实验配置与复跑命令`（附软件版本与随机种子）
   - `2. 核心定量结果表`（完整分母，同时列 `strict_ok` 与 `physically_seated`）
   - `3. 关键物理发现与反例`（列举具体失败案例编号与原因）
   - `4. 限制、异常与负结果`（实事求是，不隐藏）
   - `5. 给大脑（Gemini）的验收决策点`（明确指出对下一步理论公式或实验参数的影响）
3. **拉取合并并推送到 GitHub `main`**：
   ```bash
   git pull --rebase origin main
   git add doosan_contact_learning/Gemini/sprint1/
   git commit -m "exp(gemini-sprint1): 完成 S1-A1 柔顺捕获机理分离实验与报告"
   git push origin main
   ```
4. 推送完成后，用户在本地通知 Gemini 拉取 `Gemini/sprint1/results/<任务编号>/` 进行逐项验收、修正理论公式并下达下一批指令。

---

## 4. 阶段验收记录与滚动微调（由 Gemini 验收后更新）

### 4.1 S1-A1 验收结论（提交 `2d88e55` · 2026-12-27）：**通过，放行 S1-A2**

- **核验确认**：1,960 条记录、双指标独立复算与 3 组测试（16+65+603 项全过）全部确认无误；A1 清晰揭示了四条核心物理规律：
  1. 显式横向导纳（移位卸荷）在历史失败组实现 `flat 23/23`、`D12 36/36` 无侧载稳定落座，本质区别于仅降刚度弹簧（持续顶壁）；
  2. 平移稳定落座边界与倒角宽度强相关（0 / 1 / 2 mm 倒角分别对应约 0 / −0.9~−1.2 / −1.5~−2.0 mm），无倒角时几乎无被动平移捕获；
  3. 偏航超过自由平移直壁极限（5.201°）后，所有模式严格合格均为 0，验证了定理 2 中“纯平移柔顺无法挽救超限偏航”的核心结构；
  4. 暴露出两个必须在 S1-A2 立刻修正的工程因素：① 零刚度无死区导纳存在无接触漂移（0.215 mm，反向误差复验改变了严格通过数）；② `contact_ms = 1 ms` 下高速下行引发显著冲击过载。

### 4.2 启动 S1-A2 前的 4 项执行微调（Codex 执行 S1-A2 时以此为准）

1. **统一采用实际几何口径的三项终点指标（不再沿用写死 3 mm 的旧 `evaluate()`）**：
   - `physically_seated`：有底板支承（> 0.1 N）、释放后滑移 ≤ 1 mm、深度误差 ≤ 1 mm、无过载/超时；
   - `no_side_load_seated`：满足 `physically_seated`，且释放前窗所有侧壁与中心柱法向载荷峰值均为 0；
   - `fixture_strict_ok`：满足 `physically_seated`，且按**当前工装实际间隙与实际碰撞轮廓**计算的释放前后窗内外最小几何余量 $\ge d_{\text{tol}}$（对 $c \ge 1.0\text{ mm}$ 取 $d_{\text{tol}}=0.1\text{ mm}$，对 $c < 1.0\text{ mm}$ 取 $d_{\text{tol}}=0.05\text{ mm}$，同时在 CSV 中保留原始连续最小余量 `min_outer_margin_mm`、`min_post_margin_mm`）。
2. **修复导纳无接触漂移（加死区）**：
   - S1-A2 的主柔顺执行器采用 **带 `0.25 N` 力死区的 `admittance_xy`**（对横向到达测力 $\|\tilde{f}_{xy}\|_2 \le 0.25\text{ N}$ 置零后再更新导纳，贴合真实 Doosan 旧程序 `0.25 N` 死区），须附单元测试验证无接触零漂为 0 mm；同时保留 `K4` 刚性对照子集，以分离“柔顺执行”与“模态感知选择”的贡献。
3. **力觉探触判向对非圆外槽口的显式标注**：
   - 在 `G2_d_outer_only` 和 `G4_cut_rect`（无中心柱）中，首次接触发生在**外槽口边缘**（与中心柱接触的纠偏方向相反，且接触高度为槽口高度而非柱顶高度）；请清晰实现外槽口模式的力矩反演判向（禁止读真值接触身份，仅用已知工装几何配置与到达高度/力螺旋），并在 `REPORT.md` 明确写清各工件的探触高度与方向映射公式。
4. **接触常数敏感性抽检**：
   - S1-A2 主矩阵保持 `contact_ms = 3.0`，并在 `G2_d_outer_only` 与 `G4_cut_rect` 的互补核心间隙档上额外抽检 `contact_ms = 1.0`（同步测试常规下行速度 vs 降速下行），核查视觉-力觉互补结论是否对接触常数稳健。

---

### 4.3 S1-A2 验收结论（提交 `2d382c6` · 2026-12-27）：**通过，放行 S1-A3**

- **核验确认**：3,136 条记录、448 个前缀独立重放审计、三项终点复算及 42+65+603 项测试全部通过，结果目录 2.60 MB，无数据泄漏。
- **核心发现与理论印证**：
  1. **非圆偏航刚性底线跨工件成立**：紧公差下纯力觉 M2 偏航越界的 94 例中，无侧载落座与严格合格均为 **`0/94`**；切角矩形表现出明显的**非对称自由平移偏航极限**（1.2 mm 时 `[−2.321°, +2.801°]`，0.6 mm 时 `[−1.153°, +1.387°]`），加入视觉偏航后 M3 落座率较 M2 提升超过一倍（G2 1.2 mm `8→17`，G4 1.2 mm `6→14`）。
  2. **去柱后确实存在清晰互补，且降速消除了接触常数敏感性**：G2 1.2 mm 上 M4 严格并集（`15/32`）近乎 M1/M3 单法（`8/32`）两倍；常速 1 ms 下冲击过载主导（并集 `28→7`），而**降速下行后 3 ms 与 1 ms 并集高度一致（`35` vs `33`）**，且 `仅 M3` 严格独胜升至 `10` 与 `8` 例（含 G4 1.2 mm）。
  3. **暴露出启发式力觉判向在非圆件上的根本短板（直接引出 S1-A3/A4 核心创新）**：A2 中 M2/M3 采用固定步长 `−3.75·arm/‖arm‖`，把**接触点方位**直接当作**纠偏平移方向**并硬编码幅值，在 60×36 mm 切角矩形上极易偏航/角点错配或过冲——这恰恰证明必须进入 S1-A3 量化非圆几何偏角 $\Delta\varphi_{\text{geom}}$，并在 S1-A4 改用 **CAD 接触边界反投影相容集 $\mathcal{X}_{F,m} \cap \mathcal{X}_V$**。
  4. **误差预算补记**：`0.25 N` 死区在阈内零漂严格为 0，但在无界高斯噪声下 320 条空载序列的残余漂移 P95 为 `0.0671 mm`、最大 `0.1241 mm`，后续误差账本需显式计入此项。

### 4.4 启动 S1-A3 前的 4 项精准指令（Codex 执行 S1-A3 时以此为准）

1. **直接复用本地已有前缀，不重复造轮子**：
   - 数据源 ①：`docs/V70/work/signature/windows.npz` 与 `windows.csv`（D12 的 96 个 D 件柱接触窗口，含水平组与倾斜组）；
   - 数据源 ②：本机 `outputs/gemini_sprint1/A2/` 已保存的 `G2_d_outer_only`、`G4_cut_rect`（非圆外槽口接触）以及 `G3_d_asymmetric_gap`（柱+槽混合模式）的真实探触前缀。
2. **严格拆解三类角/位置误差，重点量化非圆几何偏角 $\Delta\varphi_{\text{geom}}$**：
   - 对每一条有效触发窗口，必须**同时从 MuJoCo 接触点真值中提取**：真实接触点合力作用中心 $r_{\perp,\text{true}}$（以及实际同时接触点数 `n_contacts`、是否多点接触 `is_multipoint`）；
   - 分开报告：① 接触点反演位置误差 $\|\hat{r}_\perp^{(m)} - r_{\perp,\text{true}}\|_2$ 与接触点方位误差 $|\hat{\varphi}_{c,m} - \varphi_{c,\text{true}}|$（直接核验定理 1 上界 $\rho_m(\tilde{w}), \alpha_m(\tilde{w})$ 的覆盖率）；② **非圆几何偏角** $\Delta\varphi_{\text{geom}} = \operatorname{wrap}(\varphi_{c,\text{true}} - \varphi_{\text{corr,true}})$（对比 G1 圆柱 vs G2 D 外槽 vs G4 切角矩形）；③ 直接用接触点方位当纠偏方向的误差 $|\hat{\varphi}_{c,m} - \varphi_{\text{corr,true}}|$。
3. **误差分解必须单独列出「多点接触」**：
   - 对 D12 倾斜组误差最大的前 5 例（含 `35.72°` 案例）及 G2/G4 最大误差前 5 例，按五项逐一拆解：① 传感器噪声 $(\epsilon_f,\epsilon_\tau)$；② 高度误差 $\delta z_m$ 与摩擦切向力 $f_\perp$ 耦合；③ 多点同时接触（反演点落入凸包内导致的偏移）；④ 非圆几何偏角 $\Delta\varphi_{\text{geom}}$；⑤ 倾角引起的坐标系投影差异。**明确区分单点接触子集与多点接触子集下的定理 1 覆盖率。**
4. **在 G3 上检验定理 1 第 4 条（双模式保守可分离充分条件）**：
   - 对 `G3_d_asymmetric_gap` 的 64 个前缀，检验仅凭单帧力螺旋（不读真实接触体 ID）时，定理 1 第 4 条判据给出的「唯一柱模式 / 唯一槽模式 / 双模式重叠（保守未分离）」三类比例、真模式覆盖率与误判率，为 S1-A4 多模式交集求解提供直接输入。

---

### 4.5 S1-A3 验收结论（提交 `562350a` · 2026-12-27）：**通过，放行 S1-A4（含 3 项关键理论修正）**

- **核验确认**：544 存档窗口、3,369 帧逐点物理重建核对（合力/力矩误差 $< 2\times 10^{-10}\text{ N}$ / $2\times 10^{-12}\text{ N}\cdot\text{m}$）、62+65+603 项全量测试通过，结果目录 1.09 MB，无泄漏。
- **三大决定性物理发现（直接定调论文核心机制与 S1-A4 设计）**：
  1. **彻底破案 D12 倾斜组 `35.72°` 与非圆件方向错配根因**：`D12-23-H40`、`D12-27-H40` 等最大误差前 5 例中，接触点反演方位误差本身仅 `0.96°–14.8°`，高度耦合不足 `0.003°`，**真正的支配误差是高达 `29°–31°` 的几何偏角 $\Delta\varphi_{\text{geom}}$**；而在去柱非圆外槽上，即使反转 180°，`G2` 和 `G4` 的几何偏角中位数仍达 **`36.53°` 和 `36.41°`**（单点可达 `141°`）。这从物理上宣判了“把力矩直接当纠偏方向箭头”在非圆件与微倾角下的局限性，**强力证明必须改用 CAD 接触边界反投影相容集 $\mathcal{X}_{F,m}(\tilde{w})$**（A3 已验证 `boundary_distance` 对 G2 3 ms 覆盖 `94/94`、G4 3 ms/1 ms 覆盖 `64/64`）。
  2. **发现“最小探触预载定律（Probing SNR Law）”**：满足前提的单点位置界覆盖 **`217/217`（100%）**，但仅 41 帧有有限角界（G4 为 `0/64`）——根因在于：① 轻触触发点 $F_z \approx 0.4\text{–}0.9\text{ N}$ 过低；② 示例噪声预算 `0.15 N / 0.010 N·m` 远大于仿真实际噪声（D12/D13 实噪标准差仅 `0.03 N / 0.001 N·m`），导致 $\rho \approx 40\text{ mm} > R_{\min}$。按定理 1 反算，在 XJC 级噪声下要获得有辨识力的位置球，**探触阶段须受控加压至 `3–5 N` 预载并采用稳态多帧均值降噪**。
  3. **G3 仅靠单帧力螺旋不可分离（`0/64` 保守重叠，真模式覆盖 `64/64`）**：因为两模式均在工件底面（$z = -20\text{ mm} \implies s_{12}=0$）且径向包络重叠；后续多模式融合须结合**已到达的编码器高度区间 $z_{\text{enc}} \pm \epsilon_z$** 先筛可行模式，高度仍重叠时再严格取模式交集 $u \in \bigcap_{m\in\mathcal{M}_{\text{cons}}}\mathcal{U}_m$。

### 4.6 启动 S1-A4 前的 5 项精准执行指令（Codex 执行 S1-A4 时以此为准）

1. **核心算法升级：用「CAD 接触边界反投影相容集 $\mathcal{X}_{F,m} \cap \mathcal{X}_V$」彻底替代启发式力臂箭头**：
   - 在 `Gemini/sprint1/src/continuous_fusion.py` 中，复用 A3 已验证的 `boundary_distance` 思想，构造**连续视觉误差集合 $\mathcal{X}_V$ 与力觉 CAD 反投影相容集 $\mathcal{X}_{F,m}(\tilde{w})$ 的交集 $\mathcal{X}_{VF}$**；
   - 对每个偏航候选 $\phi$，在 $\mathcal{X}_{VF}$ 的平移包络（用凸包/椭球外包支撑函数）上用 **3 变量连续 LP/SOCP**（`scipy.optimize.linprog` 或解析/锥规划）求解最大公共裕度与最小视觉一致代价的安全纠偏动作（同时保留动作行程约束 $\|u\|_2 \le s_{\max}$）；
   - 当存在多个相容模式时，严格在**所有相容模式并集的外包（即动作取交集 $u \in \bigcap_m \mathcal{U}_m$）**上求解，严禁只选最有利模式；无可行动作时显式记录 `abstain_phase_V`，并同步单列一个降级回退分支（如 `X_VF` 质心/最小违约目标）对比，不得隐藏退出率。
2. **明确分离两套噪声预算与探触预载，彻底解决 S1-A3 暴露的低载 SNR 瓶颈**：
   - **测试集 1（D13 遮挡/屏蔽新帧 48 前缀离线+闭环复测）**：直接复用 D13 的 48 个共同前缀在「屏蔽新帧」条件下对比；**分别报告**两档事先由独立空载噪声流标定（禁止看测试结果调参！）的传感误差预算：① `calibrated_window_budget`（基于对应噪声生成器的 5 帧窗口 99.5% 分位界）；② `xjc_conservative_budget`（`0.15 N / 0.010 N·m`），清晰展示传感信噪比对联合压缩能力的定量影响。
   - **测试集 2（核心主战场：非圆紧公差 `G2_d_outer_only` 1.2 / 0.6 mm 与 `G4_cut_rect` 1.2 / 0.6 mm，各 32 个独立初姿）**：
     - 统一采用 A2 验证稳健的**降速下行（4.05 s）+ 带 `0.25 N` 死区 XY 导纳 + 高位调平**；
     - **关键物理升级（基于 A3 最小预载定律）**：探触触发后不再停在 `0.35 N`，而是低速受控压至**目标预载 $F_z \in [3.0, 4.5]\text{ N}$**（远低于 `12 N` 保护限）保持 `50 ms` 取稳态窗均值，同时对比「原 `0.35 N` 轻触」vs「`3.5 N` 受控预载」两档，直接验证理论预测的 SNR 相变！
3. **两个柔顺层级严格对比（验证定理 2 核心结构）**：
   - `F1_rigid_convex`：仅按刚体直壁余量（$r_{\text{cap}}=0$，容差 0.10 / 0.05 mm）求解；
   - `F2_compliant_convex`：严格保持**偏航直壁可行性**（$\mathcal{Q}_\cap \ne \varnothing$，不给偏航放水），仅对平移余量引入由 A1 独立标定的保守柔顺捕获余量 $r_{\text{cap}}$（须事前固定并在报告中标明来源，例如针对 2 mm 倒角 + 导纳取保守内界 $r_{\text{cap}} \in \{0.5, 1.0\}\text{ mm}$ 做敏感性对照，绝不事后按测试结果反推）。
4. **必须包含的 6 组完全公平在线对照**（共享前缀、调平、降速导纳、8 mm 行程与 12 N / 0.5 Nm 保护）：
   - `M1_vision_only`、`M2_wrench_heuristic`（A2 的力臂+视觉偏航）、`M3_fixed_weight_fusion`、`M4_adaptive_conf_fusion`（按视觉半径与定理 1 误差半径反比加权）、`F1_rigid_convex`、`F2_compliant_convex`（均同时报纯严格退出口径与带降级回退口径，以及三项终点 `P / N / S`）。
5. **强制耗时基准与五相区边界核查**：
   - 记录 `F1 / F2` 单次在线决策的 **P50 / P95 / P99 / Max 耗时（ms）**（单独计时，含 `boundary_distance` 过滤与 LP/SOCP 求解）；
   - 统计实际测试样本落入理论**五类决策区域（I–V）**的分布，检验理论事前预测的“相区 IV（必须融合区）”中 `F1/F2` 相对单模态的真实净挽回率。

### 4.7 S1-A4 验收结论（已通过 — 提交 `735dc8c`）

- **验收状态**：**PASS（A+ 级工程执行与科研诚实度）**。完整交付 21 个文件、`results/A4/`（3.09 MB），Sprint 1 单测 93/93 + 全仓回归 603/603 + V70 专项 65/65 全绿，零基线代码篡改、零数据泄漏；主动构造了不依赖外包凸包的独立两点冲突检验（`a4_witness.py`，在 229/256 非圆窗证明真冲突），严格分离门控与降级回退。
- **大脑采纳的 3 项关键复审判断**：
  1. **完全接受 A4 测试域 352/352 落入相区 V 的负结果，并查明双根因**：① 非圆组 `205/256` 死于 `yaw_envelope`，因为沿用的合成视觉偏航误差 `±3.0°`（宽 `6.0°`）超出 `G2 0.6/1.2 mm`（`2.01° / 4.05°`）和 `G4`（`2.54° / 5.12°`）的直壁偏航上限；② 其余 `125/352` 死于 `uncertainty`，因为 `4–5 mm` 视觉误差盘（直径 `8–10 mm`）经单壁半空间裁剪后切向弦长仍远超有效容许宽度，且 D13 归档探触力中位仅 `0.48 N`（未做 `3.5 N` 预载）、非圆 50 帧预载仍套用单帧保守 XJC 预算（$\rho \approx 5.5\text{–}6.4\text{ mm}$）。而单测已证实进入真实眼在手精度带（如 `3.5 mm, ±0.25°, 4 N`）后相区 IV 确实存在。
  2. **彻底破案 37/128 非圆预载误排的力学根因（多点压心凸包跨腔）**：独立复算表明，单点接触窗口真值保留率 **`42/42`（100%）**；全部 **`37/37` 例误排**均满足 `contact_min >= 2`，且典型误排（如 `G2-in0-out1.2-04`、`G4-in0-out1.2-04/13`）位于槽顶平面 `z = 39.92–40.00 mm`、侧滑仅 `0.02–0.04 mm`。这是非凸外槽在平底多点接触时合成压心 CoP 跨过腔口转角所致，已写入 `theory_framework.md` **定理 1b**（含内摩擦抵消的多点误差半径 $\rho^{\text{mp}}$ + Carathéodory 3-壁子集分解）。
  3. **剔除先验裁剪假阳性**：虽然 `F1+` 回退在 352 窗总表上高于 `M1–M4`（S: `36.9%` vs `28.1%–31.2%`，过载最少 `69` vs `83–140`），但大量胜出例 `area_ratio == 1.0`，实际收益来自 `‖t‖ ≤ 6 mm` 工作域先验裁剪与 Minimax 居中收缩而非力觉裁剪。后续实验必须加入 **`M1_prior_clipped`** 公平对照。

---

### 4.8 【当前激活指令】S1-A5：多点压心凸包修正、二维五相区相图与真实精度带闭环验证

> **执行定位**：S1-A5 是 Sprint 1 仿真线的**决定性收官验证**（预计运行耗时控制在 15–45 分钟内，请严格复用 A4 已有归档前缀，不做无谓的全网格暴力动力学仿真）。全部产出写入 `Gemini/sprint1/results/A5/`，不触碰任何基线代码与 `operation_manual.*`。完成后停在 S1-A5 并提交推送，等待大脑验收（**暂不启动实机 B1–B6，等用户实机布置完成后再通知**）。

#### 1. 核心理论升级：按 `theory_framework.md` 定理 1b 实现多点压心凸包反投影
- 在 `Gemini/sprint1/src/continuous_fusion.py`（或新建 `a5_multipoint.py` 复用公共工具，**不得破坏现有 A4 测试**）实现：
  1. **多点平面接触反演半径 $\rho_m^{\text{mp}}(\tilde{w})$**：在 $\tilde{f}_z > \epsilon_f$ 时，将高度耦合项升级为覆盖多点内摩擦抵消的
     $$\rho_m^{\text{mp}}(\tilde{w}) = \frac{\epsilon_\tau + \big(|\hat{z}_m| + R_{\max,m}\big)\epsilon_f + \delta z_m\,\mu\big(\tilde{f}_z + \epsilon_f\big)}{\tilde{f}_z}$$
     （外槽/柱模式均按事前固定摩擦上界 $\mu_{\max}$ 计算，如仿真已知标称 $\mu = 0.18$ 时取保守界 $\mu_{\max} = 0.25$，须在报告中事前写明，禁止看测试结果调参；对单点已知或取与单点公式较大值确保不放宽任何保守性）。
  2. **Carathéodory 非凸外槽连续反投影（$1 \le |\mathcal{J}| \le 3$）**：
     - 对每个偏航薄片 $[\theta_{\text{lo}}, \theta_{\text{hi}}]$（仍用 `0.5°` 步长及中角弦长/倾角余量外包 $\Delta_{\text{slab}}$），枚举外槽壁面非空子集 $\mathcal{J} \subseteq \{1,\dots,m\}$（$1 \le |\mathcal{J}| \le 3$）：
       - **第一步（同时悬挑多边形）**：$T_{\mathcal{J}} = \text{base} \cap \bigcap_{j \in \mathcal{J}}\{t : n_j^\top t \ge b_j - (h_{\mathcal{P}}(R_{\bar{\theta}}^\top n_j) + \Delta_{\text{slab}})\}$；若 $T_{\mathcal{J}} = \varnothing$ 直接剪除。
       - **第二步（压心凸包相容检验）**：
         - 若 $|\mathcal{J}| = 1$（$\mathcal{J}=\{j\}$）：保留 A4 的精确单壁裁剪；
         - 若 $|\mathcal{J}| \in \{2, 3\}$：对每个 $j \in \mathcal{J}$ 构造该壁在 $T_{\mathcal{J}}$ 上的最大可能悬挑带 $U_j(T_{\mathcal{J}}) = \{q \in \mathcal{P}_{\text{pad}} : n_j^\top R_{\bar{\theta}} q \ge b_j - \max_{t\in T_{\mathcal{J}}} n_j^\top t - \Delta_{\text{slab}}\}$，检验 $\operatorname{dist}\big(\hat{q},\ \operatorname{conv}(\bigcup_{j\in\mathcal{J}} U_j(T_{\mathcal{J}}))\big) \le \rho_{\text{rim}}^{\text{mp}}$；通过即保留凸分片 $T_{\mathcal{J}}$，否则剪除。
     - 中心柱模式本身为凸支承面，沿用并替换为 $\rho_{\text{post}}^{\text{mp}}$。
     - 保留完整单元测试，验证：① 任意 2-点/3-点跨腔接触合成算例 100% 保留真位姿；② 单侧悬挑时能剪除对侧错误位姿；③ 反泄漏（只读 `SensorInput`）。

#### 2. 独立噪声预算标定与 D13 受控预载补齐（严禁看测试结果调参）
- **两档严格事前标定的噪声预算**（均仅由独立空载噪声流统计，不触碰测试窗）：
  1. `xjc_conservative_budget`：`0.15 N / 0.010 N·m`（单帧保守规格）；
  2. `calibrated_preload50_budget`：用与 A2/D13 各自噪声生成器同分布、但独立种子（如 4,096 条独立空载流）抽取连续 50 帧均值的三维力范数与三维力矩范数 **99.5% 分位数**（分别对应 D13 噪声流与 A2 噪声流，分别报告具体数值，并说明边际分位语义）。
- **补齐 D13 受控预载分支**：从 A4 已验证的 48 个 D13 冻结前缀出发，复用与 `G2/G4` 相同的 `press()` 受控预载逻辑（目标 `3.5 N`，稳态 `[3.0, 4.5] N` 保持 50 ms，限幅 `12 N` 保护），解决 D13 归档中位力仅 `0.48 N` 的低载瓶颈（`G2/G4` 直接复用 A4 已跑完的 128 个预载分支点快照，不重复跑探触）。

#### 3. 任务一：A4 176 组预载分支点上的「单壁 vs Carathéodory 多点 CoP」回归核验（零新动力学）
- 在全部 176 个预载分支点（`D13 48` + `G2 64` + `G4 64`，分 `calibrated_preload50_budget` 与 `xjc_conservative_budget`）上直接对比：
  - 旧 `A4 single-wall` vs 新 `A5 multipoint-CoP` 的：① `frame_contains_truth`（分支点末帧真位姿保留率）；② `initial_check`（初始位姿保留率）；③ `empty_joint` 空集率；④ 非空面积压缩比 `nonempty_area_ratio`；⑤ 串行求解耗时 P50 / P95 / Max（ms）。
- **明确验收指标**：检验 `G2/G4` 原先 `37/128` 误排与 `21/128` 空集是否被多点 CoP 凸包基本消除（逐例交代任何残余误排原因，如深倒角倾斜法向或 99.5% 分位尾噪声）。

#### 4. 任务二：二维五相区相图扫描 $(\epsilon_{t,V} \times \epsilon_{\theta,V})$（离线精确规划，覆盖真实 D435i 精度区）
- 在全部 176 个预载物理分支点上，按 5 个工装间隙分组：`D13 (3.0 mm, n=48)`、`G2 (1.2 mm, n=32)`、`G2 (0.6 mm, n=32)`、`G4 (1.2 mm, n=32)`、`G4 (0.6 mm, n=32)`。
- 扫描覆盖真实眼在手相机与退化视觉的二维误差网格（共 7 × 6 = 42 格）：
  - $\epsilon_{t,V} \in \{0.6,\; 1.0,\; 1.5,\; 2.0,\; 2.5,\; 3.0,\; 4.0\}\text{ mm}$
  - $\epsilon_{\theta,V} \in \{0.25^\circ,\; 0.5^\circ,\; 1.0^\circ,\; 1.5^\circ,\; 2.0^\circ,\; 3.0^\circ\}$
- **严格可复现、无泄漏的视觉观测构造**：对每个分支点与每格 $(\epsilon_{t,V}, \epsilon_{\theta,V})$，用固定独立随机种子从该分支点**末帧真位姿**周围的均匀误差圆盘 $\mathcal{B}(t_{\text{fork}}, \epsilon_{t,V})$ 与均匀偏航区间 $[\theta_{\text{fork}}-\epsilon_{\theta,V}, \theta_{\text{fork}}+\epsilon_{\theta,V}]$ 中生成唯一观测 $(\hat{t}_V, \hat{\theta}_V)$（确保视觉观测满足其声称的误差界，不构造越界视觉破坏相图语义；并在每个格点上对 `F1 (cap=0)` 与 `F2 (cap=0.5 mm)` 分别计算相区 I / II / III / IV / V 占比，同时输出 `calibrated_preload50_budget` 为主图、`xjc_conservative_budget` 为附表对照）。
- 产出高质量论文级相图 `Gemini/sprint1/results/A5/figures/phase_diagram_2d.png`：清晰叠加**定理 2 理论偏航上限 $\epsilon_\theta^*(c)$ 虚线**与**刚体/柔顺纯视觉平移临界线 $\epsilon_t^{\text{suff}}(r_{\text{cap}})$**，直观展示 **Phase II → Phase IV（必须融合带）→ Phase V（不可认证退出区）** 的相变全貌。

#### 5. 任务三：代表性真实精度工况的完整 6-DOF MuJoCo 闭环对照（含 `M1_prior_clipped` 公平基线）
- 事前固定 **3 个贴近真实 D435i 眼在手精度的工况点**（不看闭环结果事后挑点），使用 `calibrated_preload50_budget` + 新 Carathéodory 多点 CoP 求解器跑完整 6-DOF MuJoCo 闭环（共享预载分支点、高位调平、4.05 s 降速 + 0.25 N 死区导纳、8 mm 行程、12 N / 0.5 Nm 保护）：
  - **工况 R1（高精度眼在手）**：$\epsilon_{t,V} = 1.5\text{ mm},\; \epsilon_{\theta,V} = \pm 0.5^\circ$ → 在 `G2 1.2 mm (32)`、`G2 0.6 mm (32)`、`G4 1.2 mm (32)`、`G4 0.6 mm (32)` 上运行；
  - **工况 R2（中等精度眼在手）**：$\epsilon_{t,V} = 2.0\text{ mm},\; \epsilon_{\theta,V} = \pm 1.0^\circ$ → 在 `G2 1.2 mm (32)`、`G4 1.2 mm (32)`、`D13 3.0 mm (48)` 上运行；
  - **工况 R3（视觉退化 / 遮挡 D13）**：$\epsilon_{t,V} = 3.5\text{ mm},\; \epsilon_{\theta,V} = \pm 0.5^\circ$ → 在 `D13 3.0 mm (48)` 上运行（直接验证单模态失败而联合在相区 IV 挽回的闭环表现）。
  （合计 288 组独立工况窗口，远小于 A2 规模，8 核并行约 10–20 分钟完成。）
- **7 组完全公平在线对照**（全部同步报 `P / N / S`、`load` 过载次数、严格放行率、**条件错误放行率** `executed & !P / !N / !S`、以及 **相区 IV 子集净挽回率**）：
  1. `M1_vision_only`（原视觉目标限行程）
  2. **`M1_prior_clipped`**（**新增核心公平基线**：将视觉误差盘同样先裁剪到 `‖t‖ ≤ 6 mm` 工作域与偏航先验内，再取中心或视觉最近点作为纠偏目标——彻底剥离工作域先验收缩的假阳性增益！）
  3. `M2_wrench_heuristic`
  4. `M3_fixed_weight_fusion`
  5. `M4_adaptive_conf_fusion`
  6. `pure_wrench_no_yaw`
  7. `F1_rigid_convex` & `F2_compliant_convex`（`cap=0.5 mm`，仍严格分开报告**纯严格放行**与**降级回退**两列，严禁混算！）
- 同步对比 `xjc_conservative_budget` 在 R1–R3 上的离线门控与相区分布（或直接跑闭环，如耗时允许）以量化低/高传感信噪比对相区 IV 宽度的影响。

#### 6. S1-A5 交付物清单（全部位于 `Gemini/sprint1/results/A5/`）
- `REPORT.md`（结构与 A4 一致：复跑命令、多点 CoP 回归对比表、二维相图汇总表、R1–R3 闭环 7 方法总表与相区 IV 净挽回/条件错误放行率表、失败反例、限制与负结果、给大脑的验收决策点）
- `multipoint_audit.csv`（176 预载分支点的 A4 单壁 vs A5 多点 CoP 逐例核验）
- `phase_grid.csv`（5 工装 × 42 误差格 × 2 预算 × F1/F2 的完整五相区统计）
- `closed_loop_summary.csv` & `closed_loop_pairs.csv`（R1–R3 闭环总表与含 `M1_prior_clipped` 的四格配对表）
- `timing.json`、`metrics.json`、`tests.log`
- `figures/phase_diagram_2d.png` & `figures/closed_loop_regimes.png`（高分辨率、中文或清晰英文图注、无重叠标签）

#### 7. S1-A5 验收红线（严防任何作弊或失真）
- 若多点 CoP 凸包在 R1–R3 中仍出现严格放行后失败（条件错误放行 > 0），**必须逐例披露失败物理原因**（例如倒角切向滑移、预载后残余微倾角、边际 99.5% 噪声超界等），绝不事后放宽容差掩盖；
- 若在真实精度区间 R1–R3 中相区 IV 占比依然很低（例如 `< 5%`），**如实报告并给出具体几何原因**，为大脑决定是否转向「两步/边角触探」或直接锁定实机实验设计提供硬证据。

### 4.9 S1-A5 验收结论（已通过 — 提交 `4cda27c`）

- **验收状态**：**PASS（A+ 级科研严谨度与论文级图表）**。完整交付 21 个文件、`results/A5/`（2.83 MB），Sprint 1 单测 112/112 + 全仓回归 603/603 + V70 专项 65/65 全绿，零基线代码修改、零数据泄漏。
- **大脑确认的 4 项决定性结论与战略决策（用户已拍板锁定路线 A）**：
  1. **定理 1b 多点压心凸包完全修复非圆误排**：非圆件 `G2/G4` 原 `37/128` 初姿误排全部归零（`128/128 = 100%`）、`21/128` 空集全部归零（`0/128`）；D13 `H=20 mm` 等高柱槽同时受力造成 4 例跨模式混合承载反例，已正式归档为定理 1b 跨模式边界。
  2. **定理 2 二维相图边界高度吻合实证**：`phase_diagram_2d.png` 清晰证实解析平移充分线与偏航上限虚线横跨全部 5 工装精确预测了相区 II → V 跃迁；严格门控 `F1` 实现 `54/54`（`0.0%` 错误放行率），`F2` 实现 `66/66` P/N 零错误（2 例 S 失败根因已查明：释放后滑移与回提参考系错位）。
  3. **确证纯非圆外槽「单次平底垂直触探」的物理天花板**：保真覆盖多点压心后面积比回升至 `96.7%–99.6%`，叠加单壁切向不可观性，导致纯非圆外槽单次平触相区 IV 仅 `1 / 10,752`（`0.009%`）；且补入 `M1_prior_clipped` 后单触回退无稳定增益。
  4. **路线锁定（路线 A）**：将 S1-A5 的单触天花板证明直接转化为论文核心动机，升级至 `theory_framework.md` **V1.3 新定理 3（相图驱动受控垂直触探的精确凸集雕琢与有限步认证）**，启动 **S1-A6** 验证路线 A 破局效果（实机 B1–B6 仍暂缓，等待用户实机布置完成通知）。

---

### 4.10 【当前激活指令】S1-A6：相图驱动受控垂直触探与多触点精确凸集雕琢（路线 A 核心破局验证）

> **执行定位**：S1-A6 直接检验 `theory_framework.md` V1.3 **新定理 3** 的核心命题：在纯非圆紧公差工装（`G2` D 外槽、`G4` 切角矩形）上，当视觉处于 **相区 II** 时 **0 次探触直放**；当视觉处于 **相区 V**（单次视觉 `M1/M1p` 大量碰撞过载失败、单次平触无相区 IV）时，**相图驱动的按需慢速垂直轻触 + 精确凸集雕琢（平顶外半空间补集挖除 + 倒角入深交集与摩擦锥壁面约束）** 能否在 $K_{\max} = 4$ 步内大幅恢复认证相区 IV，并在**真实物理落座率 `P`、无侧载率 `N`、严格余量 `S` 及零过载安全性**上同时显著超越单步基线（`M1`、`M1p`、`M4`）以及**同预算盲探基线（`B_fixed_probe`）**。  
> **红线**：全部代码与产出写入 `Gemini/sprint1/src/a6_*.py`、`Gemini/sprint1/tests/test_a6_*.py` 和 `Gemini/sprint1/results/A6/`；**严禁修改基线代码、既有 A1–A5 测试或 `operation_manual.*`**；所有动作严格以**当前实际分支参考系**为准（彻底消除 A5 的回提参考系错位），工作域先验扩大至半径 `7.0 mm`（避免预载/偏移顶穿 `6.0 mm` 先验）。完成后停在 S1-A6 并推送至 `origin/main` 等待验收，不要启动实机 B1–B6。

#### 1. 核心算法实现：精确凸集雕琢与相图驱动按需探触（`a6_set_carving.py` + `a6_gsp.py`）
严格只接收在线可观测量（工装 CAD、视觉误差盘与偏航区间、每次探触后的延迟编码器高度 $z_k$、已到达力螺旋 $\tilde{w}_k$ 与噪声预算），**严禁读取任何真位姿、接触 ID、接触点数或底板力**：

1. **连续分片集合表示**：将当前平移-偏航相容集表示为有限连续凸分片列表 $\mathcal{X}_k = \{(P_\ell, [\theta_{\text{lo},\ell}, \theta_{\text{hi},\ell}])\}$（仍按 `0.5°` 偏航薄片处理），初始 $\mathcal{X}_0 = \mathcal{X}_V$（裁剪至半径 `7.0 mm` 的 32 面工作域与偏航先验）。
2. **第 $k$ 次调平垂直受控探触原语（纯垂直慢速轻触，100% 实机友好）**：
   - 保持高位调平（$\psi = 0$）及当前估计偏航纠偏 $\phi_k$（固定于当前 $\mathcal{X}_{k-1}$ 偏航包络中心，探触过程不旋转），高位平移至测试偏置 $u_k$（$\|u_k\|_2 \le 8\text{ mm}$）；
   - 以刚性 XY（无 XY 导纳）慢速沿 $-z_H$ 下探（例如与 A2/A4 降速一致的温和速度 `~20 mm/s`），触发以下任一条件即停：
     - **触力停止**：到达窗口 10 ms 均值 $\tilde{f}_z \ge 2.0\text{ N}$（或合力模长 $\ge 3.0\text{ N}$，保持 30 ms 取 30 帧均值作为本次观测 $(z_k, \tilde{w}_k)$，同时全程保留 `12 N / 0.5 N·m` 独立保护）；
     - **直入直壁停止**：延迟编码器显示工件底面已跌过倒角进入直壁段（$z_k < z_{\text{rim}} - w_{\text{ch}} - 0.5\text{ mm}$ 且未过载）→ **直接判定已入槽，无需回提，原地无缝切换 `0.25 N` 死区 XY 导纳插装到底！**
3. **两类精确几何集合更新（按定理 3，事前固定保守容差，禁止事后调参）**：
   - 定义落差 $d_k := z_{\text{rim}} - z_k$（以工件底面相对槽顶 `20 mm` 的入深计），设定事前固定入槽判定门限 $\delta_{\text{drop}} = 0.40\text{ mm}$、保守排除缩紧量 $\delta_{\text{excl}} = 0.60\text{ mm}$、保守包含扩容量 $\delta_{\text{incl}} = 0.50\text{ mm}$（覆盖 `±0.5 mm` 编码器/微倾角与 `~0.15 mm` 刚性弹簧柔顺偏移）：
   - **分支 A（平顶未入槽：$d_k \le \delta_{\text{drop}}$）**：
     - 对 $\mathcal{X}_{k-1}$ 中每个凸分片 $(P_\ell, [\theta_{\text{lo}}, \theta_{\text{hi}}])$，构造缩紧后的内缩入口多边形 $\mathcal{Q}_{\text{excl}}(\bar{\theta}) = \{p : n_j^\top p \le s_j(\bar{\theta}; c + w_{\text{ch}} - \delta_{\text{excl}}) - \Delta_{\text{slab}}\}$；
     - 用**精确补集分解** $\mathbb{R}^2 \setminus \operatorname{int}(-u_k + \mathcal{Q}_{\text{excl}}) = \bigcup_{j=1}^m \{t : n_j^\top(t + u_k) \ge s_{\text{excl},j}\}$ 裁剪 $P_\ell$，保留所有面积 $> 10^{-4}\text{ mm}^2$ 的非空子凸片（必要时按相近偏航薄片合并重叠/冗余小片防止分片数指数膨胀，且只做保守外包并集，绝不误删真值）；
     - 可选叠加定理 1b 多点 CoP 过滤（若叠加，须保证在合成与真实多点接触上 0 误排）。
   - **分支 B（跌入倒角段：$\delta_{\text{drop}} < d_k \le w_{\text{ch}} + 0.5\text{ mm}$）**：
     - **入深多边形精确交集**：计算当前高度保守扩张后的有效入口多边形 $\mathcal{Q}_{\text{incl}}(\bar{\theta}, d_k) := \mathcal{Q}(\bar{\theta};\, c + \max(0, w_{\text{ch}} - d_k) + \delta_{\text{incl}}) + \Delta_{\text{slab}}$，直接将所有分片 $P_\ell$ 裁剪至 $P_\ell \cap (-u_k + \mathcal{Q}_{\text{incl}})$；
     - **倒角接触带与摩擦锥壁面约束（同时提供带/不带力锥的消融对比）**：因工件停在倒角段，至少存在一条壁面 $j$ 满足下界 $n_j^\top(t + u_k) \ge s_j(\bar{\theta};\, c + \max(0, w_{\text{ch}} - d_k) - \delta_{\text{incl}}) - \Delta_{\text{slab}}$；当侧向力 $\|\tilde{f}_{\perp,k}\|_2 > 0.50\text{ N}$ 时，结合 $45^\circ$ 倒角与 $\mu_{\max}=0.25$ 摩擦锥方向筛选可能受力的壁面子集（注意保留相邻双壁同时受力的可能：凡与 $-\tilde{f}_{\perp,k}$ 夹角不超过 $90^\circ$ 的壁面或相邻壁组合均须保守保留，严禁因双壁合力误剪真壁！用独立单元测试验证单壁与相邻双壁倒角接触 100% 覆盖真位姿）。
4. **相图驱动决策循环（`F1_GSP` 与 `F2_GSP`，最大探触预算 $K_{\max} = 4$）**：
   - **$k = 0$（0 次探触门控）**：先在 $\mathcal{X}_0 = \mathcal{X}_V$ 上运行定理 2 认证求解器（`F1`: `cap = 0`，`F2`: `cap = 0.5 mm`，但在小倒角工况 `w_ch = 0.5 mm` 下 `F2` 必须按物理倒角上限自动收紧为 `cap = min(0.5, 0.5 * w_ch) = 0.25 mm`，严禁在 `0.5 mm` 倒角上沿用 `2 mm` 倒角的捕获假设！）；
     - 若通过认证（**相区 II**）→ **`probes_used = 0`**，直接调平下插！
   - **$k = 1 \dots K_{\max}$（按需探触循环）**：
     - 选点规则（纯确定性几何，无启发式手调）：
       - $k = 1$：取当前 $\mathcal{X}_0$ 的 Minimax/Chebyshev 最优中心 $u_1$（与 `M1_prior_clipped` 首步一致）；
       - $k \ge 2$：在 $\mathcal{X}_{k-1}$ 全部剩余凸分片中，找出**面积最大的分片 $P_{\ell^*}$**（若存在同坐标偏航薄片，先按平移凸包合并或以平移投影权重计面积），取其 Chebyshev 内切圆中心 $c_{\ell^*}$，令 $u_k = -c_{\ell^*}$（自动保证落在剩余最大未排除区域的核心，最大化单步挖除或入槽概率）；
     - 执行受控垂直探触 $u_k$ → 若直接入直壁则原地无缝导纳插装完毕；否则抬回高位更新 $\mathcal{X}_k$，并立即在 $\mathcal{X}_k$ 上重跑定理 2 认证求解器；
     - **一旦认证通过（恢复相区 IV！）** → 停止探触，直接从高位移动到认证安全动作 $u^*$ 执行 `0.25 N` 死区 XY 导纳插装；
     - **若 $k = K_{\max}$ 后仍未认证（仍处相区 V）** → 严格口径记为 `abstain_phase_V`，另行独立模拟最小违约回退（取 $\mathcal{X}_{K_{\max}}$ 最大剩余分片/总体 Minimax 中心），严格分开统计严格放行与带回退结果！

#### 2. 3 组代表性测试工况（256 组独立初姿，全面检验“选择性 + 破局能力”）
沿用 A2 独立种子与分层随机初姿（`G2` D 外槽、`G4` 切角矩形，每组 32 个独立初姿，全部带 `±0.5°` 初始微倾角与 A2 同源相关漂移噪声）：
- **工况 C0（相区 II 选择性对照，$n = 64$）**：`G2 1.2 mm (32)` + `G4 1.2 mm (32)`，$w_{\text{ch}} = 2.0\text{ mm}$，$\epsilon_{t,V} = 0.6\text{ mm},\; \epsilon_{\theta,V} = \pm 0.25^\circ$（验证在相区 II 下平均探触次数接近 **0**、零冗余时间代价且零错误放行）。
- **工况 H1（大视觉误差 / 遮挡退化，$n = 128$）**：$w_{\text{ch}} = 2.0\text{ mm}$，
  - `G2 1.2 mm (32)` + `G4 1.2 mm (32)`：$\epsilon_{t,V} = 3.5\text{ mm},\; \epsilon_{\theta,V} = \pm 1.0^\circ$；
  - `G2 0.6 mm (32)` + `G4 0.6 mm (32)`：$\epsilon_{t,V} = 3.5\text{ mm},\; \epsilon_{\theta,V} = \pm 0.5^\circ$。
  （此处 $\epsilon_{\theta,V} < \epsilon_\theta^*(c)$ 满足真实相机偏航能力，而 $\epsilon_{t,V} = 3.5\text{ mm} > c + w_{\text{ch}}$ 使单步视觉 `M1/M1p` 大量物理碰撞失败！）
- **工况 H2（真实 D435i 精度 + 工业小倒角紧公差，$n = 64$）**：**$w_{\text{ch}} = 0.5\text{ mm}$**（在 `a2_geometry` 独立副本或 `a6_protocol` 中生成 $0.5\text{ mm}$ 倒角版本，**不得修改原 `a2_geometry.py` 破坏旧测试**！），
  - `G2 0.6 mm (32)` + `G4 0.6 mm (32)`：$\epsilon_{t,V} = 2.0\text{ mm},\; \epsilon_{\theta,V} = \pm 0.5^\circ$。
  （真实工业紧公差 + 真实眼在手 D435i 误差，直接检验无大漏斗倒角时的真实破局能力！）

> **视觉观测生成**：同 A5，每例用独立固定种子在初姿调平后的真位姿周围均匀盘 $\mathcal{B}(t_{\text{true}}, \epsilon_{t,V}) \times [\theta_{\text{true}}-\epsilon_{\theta,V}, \theta_{\text{true}}+\epsilon_{\theta,V}]$ 内生成唯一共享视觉观测，所有方法完全配对。

#### 3. 7 组完全公平对照（含同预算盲探基线，杜绝“靠多试几次赢”）
全部方法共享相同初姿、相同视觉观测、相同高位调平、相同 4.05 s 降速 `0.25 N` 死区 XY 导纳执行器、相同 8 mm 行程与 `12 N / 0.5 N·m` 保护：
1. `M1_vision_only`（单次视觉）
2. `M1_prior_clipped`（单次先验裁剪视觉居中）
3. `M4_adaptive_conf_fusion`（单次平触 + 定理 1 半径加权，代表 A4/A5 最强单触基线）
4. **`B_fixed_probe`（关键公平基线 — 同预算 $K_{\max}=4$ 盲探）**：不做相区 II 零探触门控，不做 CAD 凸集雕琢，固定按 4 个预定义试探点（中心 $u_1$ + 沿半径 $0.6\epsilon_{t,V}$ 均匀分布的 3 个正三角形偏置点）执行完全相同的慢速垂直轻触；若某次跌入直壁或倒角则原地直接切换 XY 导纳下插，否则满 4 次后在最深跌落点下插。
5. `F1_GSP`（相图驱动受控触探 + 精确凸集雕琢 + 摩擦锥，`cap = 0`）
6. `F2_GSP`（同上，带倒角自适应保守捕获 `cap = 0.5 mm` for $w_{\text{ch}}=2.0$、`0.25 mm` for $w_{\text{ch}}=0.5$）
7. `F2_GSP_no_cone`（**消融对照**：关闭倒角摩擦锥壁面筛选，仅用高度入深交集 + 平顶补集雕琢，量化力觉方向信息的独立贡献）

#### 4. 核心定量评价与交付物（`Gemini/sprint1/results/A6/`）
- **必报核心指标**：
  - 按 `C0 / H1 / H2` 及分工装统计：`P`（物理落座）、`N`（无侧载落座）、`S`（工装严格余量）、**过载次数**、**严格认证率（含直入直壁与相区 II/IV 认证）**、**条件错误放行率（P / N / S）**、**平均与 P95 探触次数**、**总装配时间 P50 / P95（含探触时间）**、**每步真位姿保留率（`truth_retained_all_steps`）**、单步决策耗时 P50 / P95 / Max（ms）；
  - 重点统计 `F1_GSP / F2_GSP` 相对 `M1`、`M1_prior_clipped`、`M4` 及 **`B_fixed_probe`** 的配对四格净增（P / N / S 与平均探触次数差值）。
- **交付文件**：
  - `REPORT.md`、`summary.csv`、`pairs.csv`、`probe_trace.csv`（逐探触步的 $z_k$、分片数、剩余面积比、真值保留与认证状态）、`timing.json`、`metrics.json`、`tests.log`；
  - `figures/gsp_comparison.png`（C0/H1/H2 七方法 P/N/S + 过载对比图）与 `figures/set_carving_progress.png`（探触步数 $k=0\dots 4$ 下剩余面积比收缩曲线 + 认证率爬升曲线 + 探触次数分布）。
- **红线要求**：任何一步集合雕琢若出现误排真位姿，或严格认证放行后出现物理失败/过载，必须在 `REPORT.md` 逐例披露原因，不得调参掩盖。

---

### 4.11 S1-A6 验收结论与 Sprint 1 仿真阶段正式收官（已通过 — 提交 `73756db`）

- **验收状态**：**PASS（A+ 级科研诚实度与可审计性）**。完整交付 18 个文件、1,792 条闭环与 2,444 步探触轨迹、`results/A6/`（3.16 MB），Sprint 1 单测 135/135 + 全仓回归 603/603 + V70 专项 65/65 全绿，零基线代码修改、零数据泄漏。
- **核心复盘（为何仿真线在此正式收官、不再加开 S1-A7）**：
  1. **C0 零探触选择性圆满验证**：`F1/F2` 实现 **`64/64`（100% P/N/S、0 次探触、4.96 s、0 错误）**，较 `B_fixed_probe`（`7.12 s`）和 `M4`（`7.71 s`）节省 **30–36%** 周期时间。
  2. **彻底明确纯最坏集合雕琢的物理边界**：在 H1（`3.5 mm`, 2 mm 倒角）上，刚性伺服受载仍发生 `0.38–0.51 mm` 弹性横移导致 16 例倒角上界误排，仅 2 例恢复相区 IV，且因放弃倒角原地接管、反复回提重探，耗时 `12.75 s`、严格 P/N/S（`112/97/52`）全面落后于基于定理 1 解析半径加权的 **`M4` 单触（`126/120/65`, `7.71 s`）**；在 H2（`2.0 mm`, 0.5 mm 小倒角）上，缩紧排除带仅剩 0.50 mm 导致每次仅挖除 ~5% 面积，落后于同预算覆盖点轻触 + 倒角原地导纳接管的 **`B_fixed_probe`（`59/55/23`、过载由 35 降至 5，暴降 86%）**。
  3. **形成由 A1–A6 硬数据自然涌现的论文完整主线——「相图驱动三层执行架构」**：
     - **Tier 1（定理 2 相区 II 内）**：0 次探触认证直放（`100% P/N/S`, 省时 30–36%）；
     - **Tier 2（超出相区 II、在倒角可捕获带内）**：1 次受控探触 + 定理 1 半径加权 `M4` + `0.25 N` 死区 XY 导纳（H1 拿下 `98.4% P / 93.8% N / 50.8% S`）；
     - **Tier 3（超出倒角漏斗的紧公差小倒角）**：覆盖数引导的多点慢速垂直轻触 + 倒角原地导纳接管（H2 拿下 `92.2% P / 85.9% N`，过载暴降 86%）。
  4. **Sprint 1 仿真阶段正式归档结束**，立即全面转入 **Sprint 2 实机摸底与验证阶段**，详见 [CODEX_EXECUTION_PLAN_SPRINT2_HARDWARE.md](CODEX_EXECUTION_PLAN_SPRINT2_HARDWARE.md)。

---

### 4.12 【当前最终激活指令】S1-Final：统一 `PG-3T` 零样本留出盲测与仿真阶段完整收官

> **执行定位**：用户要求**暂不动实机（Sprint 2 冻结待命），先彻底完成仿真阶段的高标准收官**。S1-Final 是 Sprint 1 的**最后一个仿真任务**（预计总计 960 条新闭环，8 核并行约 10–15 分钟跑完），完成两件事：① 把 `theory_framework.md` V1.4 **命题 3** 的单一确定性在线算法 **`PG-3T`（零拟合超参数）** 在 **A6 原 256 例** 与 **192 例全新未见留出工况（含全新第三种非圆工件 `G5`）** 上一次性盲测定案；② 输出一份可直接支撑论文 Section III–V 的仿真收官总账 `Gemini/sprint1/SIMULATION_CLOSEOUT.md`。  
> **红线**：全部新代码写入 `Gemini/sprint1/src/s1_final_*.py`、`Gemini/sprint1/tests/test_s1_final.py`，结果写入 `Gemini/sprint1/results/FINAL/` 及 `Gemini/sprint1/SIMULATION_CLOSEOUT.md`；**严禁修改任何基线代码、既有 A1–A6 测试或 `operation_manual.*`；严禁触碰任何实机硬件脚本**。完成后提交推送至 `origin/main` 并停在 S1-Final 等待验收。

#### 1. 统一在线算法 `PG-3T`（严格按 `theory_framework.md` 命题 3，零拟合超参数）
- 仅输入在线可观测量 `Vision(fixture, bevel, camera, radius, yaw_error)` 与观测流，严禁读取真位姿或工况标签：
  1. **精确漏斗先验命中概率 $p_{\text{hit}}^{\text{exact}}$**：在偏航区间 $[-\epsilon_{\theta,V}, +\epsilon_{\theta,V}]$ 上按 $\le 0.25^\circ$（或 Gauss-Legendre / 中点积分）精确计算 $\mathcal{Q}(\theta; c + w_{\text{ch}}) \cap \mathcal{B}(0, \epsilon_{t,V})$ 的面积并除以 $\pi \epsilon_{t,V}^2$（与视觉盘 32 面一致），作为纯几何无参指标（同时附报告刚体/柔顺 `F2` 捕获半径 `cap = min(0.5, 0.5 * w_ch)` 下的相区 II 判定）；
  2. **确定性三层路由（唯一硬边界：$p_{\text{hit}}^{\text{exact}} = 0.50$）**：
     - **Tier 1（`certify(v, initial(v), cap)` 通过，相区 II）** → **0 次探触**，直接执行认证安全动作 `(u^*, φ^*)` + 高位调平 + `0.25 N` 死区 XY 导纳；
     - **Tier 2（未通过相区 II，且 $p_{\text{hit}}^{\text{exact}} \ge 0.50$）** → **1 次受控探触 + 定理 1 半径加权 `M4`** + 高位调平 + `0.25 N` 死区 XY 导纳；
     - **Tier 3（未通过相区 II，且 $p_{\text{hit}}^{\text{exact}} < 0.50$）** → **覆盖数引导多点慢速垂直轻触（同 A6 `B_fixed_probe`：$K_{\max}=4$，中心 + $0.6\epsilon_{t,V}$ 正三角覆盖点，触及倒角或直壁立即原地无缝切换 `0.25 N` 死区 XY 导纳插装）**。
- 同步记录 **`PG-3T_rigid`**（Tier 1 用 `cap = 0` 的刚体消融）以对比 `cap = 0` vs `cap = min(0.5, 0.5*w_ch)`。

#### 2. 两套验证集：已有 A6 汇总 + 全新未见留出盲测（彻底杜绝事后拟合质疑）
- **集合 A（A6 256 例统一核算 — 零重复跑旧基线）**：
  - 直接在 A6 的 256 个 `C0 / H1 / H2` 条件下运行 `PG-3T`（与已有 `M1 / M1p / M4 / B_fixed_probe / F2_GSP` 共享完全相同的初姿、视觉观测与噪声流；若某例路由至对应分支且动作完全一致，可直接复用并核验轨迹哈希），输出 `PG-3T` 相对 5 个单策略基线的 **256 例全口径对比总表**（`P / N / S / 过载 / 平均探数 / 装配 P50 秒 / 路由分布`）。
- **集合 B（全新未见留出泛化测试集 — 192 例新鲜初姿，从未在 A1–A6 中出现）**：
  - **子集 B1：全新第三种非圆工件 `G5_asym_pentagon`（非对称五边形凸外槽，$n = 96$）**：
    - 独立在 `s1_final_geometry.py` 中构造一个真正的非对称凸五边形外槽（例如标称外包尺寸约 `64 × 44 mm`，截去一个 `14 × 14 mm` 大角与一个 `8 × 20 mm` 非对称斜边，保证 5 条直壁两两不等、无镜面对称性！不改动原 `a2_geometry.py`），采用与 A6 相同的 0.5 ms 积分、3 ms 接触、0.18 摩擦、`±0.5°` 初始微倾角、全新独立随机种子 `270217` 生成 3 组各 32 个分层初姿：
      - `U1_G5_easy`（预期命中 Tier 1）：$c = 1.0\text{ mm},\; w_{\text{ch}} = 1.5\text{ mm},\; \epsilon_{t,V} = 0.5\text{ mm},\; \epsilon_{\theta,V} = \pm 0.25^\circ$（$n=32$）
      - `U2_G5_mid`（预期命中 Tier 2）：$c = 1.0\text{ mm},\; w_{\text{ch}} = 1.5\text{ mm},\; \epsilon_{t,V} = 2.6\text{ mm},\; \epsilon_{\theta,V} = \pm 0.75^\circ$（$n=32$）
      - `U3_G5_tight`（预期命中 Tier 3）：$c = 0.6\text{ mm},\; w_{\text{ch}} = 0.5\text{ mm},\; \epsilon_{t,V} = 2.0\text{ mm},\; \epsilon_{\theta,V} = \pm 0.50^\circ$（$n=32$）
  - **子集 B2：全新未见中间参数（`c = 0.8 mm`, `w_ch = 1.0 mm`）上的 `G2` 与 `G4`（$n = 96$）**：
    - 全新独立随机种子 `270218` 生成每组 32 个初姿（16 个 `G2` + 16 个 `G4`），跨 3 个全新误差点：
      - `U4_mid_easy`：$\epsilon_{t,V} = 0.4\text{ mm},\; \epsilon_{\theta,V} = \pm 0.25^\circ$（$n=32$）
      - `U5_mid_funnel`：$\epsilon_{t,V} = 2.0\text{ mm},\; \epsilon_{\theta,V} = \pm 0.50^\circ$（$n=32$）
      - `U6_mid_hard`：$\epsilon_{t,V} = 3.2\text{ mm},\; \epsilon_{\theta,V} = \pm 0.50^\circ$（$n=32$）
  - 在全部 192 例留出工况上公平对比 **5 个完整在线方法**：`M1_vision_only`、`M1_prior_clipped`、`M4_adaptive_conf_fusion`、`B_fixed_probe`、`PG-3T`（外加离线检查 `PG-3T_rigid` 分流差异），统一按 `tol = 0.10 mm`（$c \ge 1.0\text{ mm}$）或 `0.05 mm`（$c < 1.0\text{ mm}$）报告 `P / N / S / 过载 / 探触次数 / 物理耗时 / 路由比例 / McNemar 配对检验` 与串行决策耗时。

#### 3. 交付物清单（全部位于 `Gemini/sprint1/results/FINAL/` + 顶层总账）
1. `results/FINAL/REPORT.md`（完整实验报告：A6 256 例汇总 + 192 例零样本留出盲测 + 分工况与总计 McNemar 配对检验 + 任何失败反例与负结果如实披露）；
2. `results/FINAL/summary.csv`、`pairs.csv`、`routing_audit.csv`、`metrics.json`、`timing.json`、`tests.log`；
3. `results/FINAL/figures/pg3t_heldout_benchmark.png`（论文核心主图：展示 `PG-3T` 在 A6 + 全新 `G5` + 全新中间参数共 448 例上的 `P / N / S / Overloads / Cycle Time / Probes` 帕累托最优表现，一眼看出没有任何单一固定基线能同时在所有指标打赢 `PG-3T`！）；
4. **`Gemini/sprint1/SIMULATION_CLOSEOUT.md`（Sprint 1 仿真阶段终极收官总账）**：
   - 一张总览表串联 `S1-A1 ～ S1-A6 + S1-Final` 的全部提交号、样本量、核心定理验证结论、关键数字、诚实负结果边界以及全部论文可直接引用的图表路径索引，做到“打开这一页就能直接写论文 Section III–V”。

---

### 4.13 S1-Final 最终验收结论（PASS — Sprint 1 仿真阶段圆满收官！）

- **验收状态**：**PASS（A+ 级完美收官）**。核验实验提交 [`296e6c6`](https://github.com/Dextor99/doosan_vf_admittance/commit/296e6c6) 与总账提交 [`0491591`](https://github.com/Dextor99/doosan_vf_admittance/commit/0491591)（16 个文件、`results/FINAL/` 2.73 MB、Sprint 1 单测 **157/157** + 全仓回归 **603/603** + V70 专项 **65/65** 全绿、2,240 条公开 CSV 逐例指令重放完全一致、零泄漏、零基线修改）。
- **核心成果锁定（可直接写入论文 Section III–V）**：
  1. **精确无调参几何积分**：`s1_final_geometry.py` 采用格林公式精确多边形-真圆交面积 + 4 点复合 Gauss–Legendre 积分（相对 `0.0625°` 加密复核最大差 $< 3.1\times 10^{-6}$），以 $p_{\text{hit}}^{\text{exact}} = 0.50$ 为唯一事前无拟合分界线。
  2. **192 例全新留出盲测过硬**：在全新无镜面对称五边形 **`G5_asym_pentagon`（96 例）** 与全新中间参数 **`0.8 mm / 1.0 mm`（96 例）** 上，统一算法 `PG-3T` 取得 **`P = 188/192 (97.9%)`、`N = 167/192 (87.0%)`、`S = 104/192 (54.2%)`、仅 `4` 次过载（2.1%）**，较固定盲探严格余量 `S` 净增 **+19 例（$p = 0.000878$）**，较单触 `M4` 物理落座 `P` 净增 **+25 例（$p = 5.96\times 10^{-8}$）**，较纯视觉过载暴降 **-90.7%（43 → 4）**。
  3. **448 例全口径帕累托非支配**：合并已知集与留出集共 448 例，`PG-3T` 达到 **`P = 97.5%`、`N = 90.6%`（全场第一）、`S = 57.1%`（全场第一）、过载 `2.5%`（较视觉暴降 88.9%）、平均探触 `1.15` 次**，且所有 3 项限制（U1 两例释放后滑移失分、4 例留出过载、首步 P95 耗时 `26.7 ms > 20 ms`）均已在 [SIMULATION_CLOSEOUT.md](sprint1/SIMULATION_CLOSEOUT.md) 中诚实披露。
- **阶段状态**：**Sprint 1 仿真阶段彻底关闭归档**。下一步待用户通知后，直接解冻 [CODEX_EXECUTION_PLAN_SPRINT2_HARDWARE.md](CODEX_EXECUTION_PLAN_SPRINT2_HARDWARE.md) 启动实机 **S2-B1**！

---

### 4.14 【补充 P0+P1 审稿防线实验】S1-Boundary：证明 CAD 几何计算、偏航耦合与柔顺捕获的不可替代性

> **设立背景（吸收独立外部审稿人精准指摘）**：外部审稿核查 `results/FINAL/routing_audit.csv` 发现，在已有 448 例中，由于三层样本参数间距过大（$\Phi_{\text{funnel}}$ 缺失 `0.35–0.58` 临界带），一个**完全不看 CAD 轮廓、不看偏航误差、不做柔顺捕获的 3 标量规则**（$r \le c \to \text{T1}$；$c < r \le \sqrt{2}(c+w) \to \text{T2}$；否则 $\to \text{T3}$）与 `PG-3T` 的路由一致率高达 `448/448`（100%），且 `PG-3T_rigid` 与 `PG-3T` 在 448 例上无一次换层。  
> **核心目标**：保留既有 448 例不动，仅补充一轮极精简、事前经数学精确验算锁定坐标的独立边界对照实验 **S1-Boundary**（共 **4 个小套件、约 288 个全新留出初姿**，8 核约 10–15 分钟跑完），正面回答 RA-L 审稿人的 4 个必问问题。全部代码写入 `Gemini/sprint1/src/s1_boundary_*.py`、测试写入 `tests/test_s1_boundary.py`、结果写入 `Gemini/sprint1/results/BOUNDARY/`；**严禁修改既有 A1–A6、S1-Final、基线代码或操作手册**。

#### 1. 事前精确验算锁定的 4 个独立边界套件（全部采用新独立种子 `270219`，每子组 32 个全新分层初姿）

所有坐标均已由大脑在 Windows 端按精确格林公式圆-多边形交面积 + 4 点 Gauss–Legendre 积分与严格 3D LP 事前算准（零事后挑点）：

1. **套件 B-Yaw（P0：固定 $(c, w, r)$，仅变偏航误差 $\epsilon_\theta$ — 击穿简单标量规则！）**
   - 参数锁定：$c = 1.0\text{ mm},\; w = 1.0\text{ mm},\; r = 0.75\text{ mm}$（因 $r = 0.75 \le c = 1.0$，**简单标量规则恒选 Tier 1 零探触**），在 `G2` 上对比两档偏航误差：
     - `BY1_G2_small_yaw`：$\epsilon_\theta = \pm 0.25^\circ$（`PG-3T` 选 **Tier 1**，验证无冗余探触，32 例）；
     - `BY2_G2_large_yaw`：$\epsilon_\theta = \pm 1.50^\circ$（$\rho_{\text{rigid}} = 0.008\text{ mm},\; \rho_{\text{rigid}}+0.5 = 0.508 < 0.75$，**`PG-3T` 切至 Tier 2 单触融合**，而简单标量规则死守 Tier 1 盲插！32 例）。
2. **套件 B-Shape（P0 最强证据：完全相同的 $(c, w, r, \epsilon_\theta)$，仅变工件非圆 CAD 形状！）**
   - 参数锁定：**$c = 0.8\text{ mm},\; w = 1.0\text{ mm},\; r = 2.30\text{ mm},\; \epsilon_\theta = \pm 1.75^\circ$**（因 $2.30 \le \sqrt{2}(1.8)=2.546$，**简单标量规则对三种工件全部盲选 Tier 2**），同时对比三种不同轮廓（各 32 例，共 96 例）：
     - `BS1_G2`（$R_{\max}=53.01\text{ mm}$）：$\Phi_{\text{funnel}} = 0.439 < 0.50 \implies$ **`PG-3T` 选 Tier 3（多点轻触防撞）**；
     - `BS2_G4`（$R_{\max}=34.99\text{ mm}$）：$\Phi_{\text{funnel}} = 0.513 \ge 0.50 \implies$ **`PG-3T` 选 Tier 2（单触融合保 `S`）**；
     - `BS3_G5`（$R_{\max}=38.83\text{ mm}$）：$\Phi_{\text{funnel}} = 0.503 \ge 0.50 \implies$ **`PG-3T` 选 Tier 2**。
3. **套件 B-Band（P0：填补 $\Phi_{\text{funnel}} \in [0.35, 0.65]$ 空白临界带，检验 `0.50` 切换阈值）**
   - 固定 `G2`、$c = 0.8\text{ mm},\; w = 1.0\text{ mm},\; \epsilon_\theta = \pm 0.50^\circ$，扫描 3 个贴近 `0.50` 的平移误差点（各 32 例，共 96 例）：
     - `BB1_r240`：$r = 2.40\text{ mm}$（$\Phi_{\text{funnel}} = 0.575$，Tier 2）；
     - `BB2_r260`：$r = 2.60\text{ mm}$（$\Phi_{\text{funnel}} = 0.490$，刚跨过 `0.50` 进入 Tier 3；且在同参数的 `G4` 上 $\Phi_{\text{funnel}} = 0.528$ 仍在 Tier 2）；
     - `BB3_r290`：$r = 2.90\text{ mm}$（$\Phi_{\text{funnel}} = 0.394$，Tier 3）。
   - 同时离线对比不同候选阈值 $\tau \in \{0.40, 0.45, 0.50, 0.55, 0.60\}$ 的 P/N/S 与过载权衡曲线（只读 `M4` 与 `B` 同源轨迹，不额外增跑动力学，用于证明 `0.50` 位于合理甜点区）。
4. **套件 B-Comp（P1：证明柔顺捕获半径 $r_{\text{cap}}$ 进入高层门控的独立收益！）**
   - 参数锁定：**$c = 0.8\text{ mm},\; w = 1.0\text{ mm},\; \epsilon_\theta = \pm 0.25^\circ,\; r = 0.85\text{ mm}$**（在 `G2 / G4 / G5` 上，刚性内切半径仅 `0.600–0.628 mm < 0.85 mm`，但柔顺扩张后达 `1.100–1.128 mm > 0.85 mm`；同时因 $r=0.85 > c=0.80$，简单标量规则与 `PG-3T_rigid` **均被迫选 Tier 2 浪费 1 次探触**，唯有柔顺感知的 **`PG-3T` 放行 Tier 1 零探触**！）。
   - 每种形状各 16 例（`G2 16 + G4 16 + G5 16 = 48` 例），直接量化**柔顺感知高层门控节省 1.00 次探触（节拍缩短 ~35%）的同时是否保持高 `P / N` 与零过载**（若出现任何过载或 `S` 损失必须如实披露）。

#### 2. 强制对比方法（完全配对，共享初姿、观测与噪声流）
- **`Simple_Scalar_Rule`**（新增核心 P0 基线：$r \le c \to$ M1p 零探触；$c < r \le \sqrt{2}(c+w) \to$ M4 单触；$r > \sqrt{2}(c+w) \to$ B 覆盖多触）
- **`PG-3T_rigid`**（高层门控 `cap = 0`）
- **`PG-3T`**（完整柔顺感知 + 精确 CAD $\Phi_{\text{funnel}}$）
- 附带单策略参照：`M1p`、`M4`、`B_fixed_probe`（复用对应路由轨迹哈希，避免重复积分）。

#### 3. 交付物（`Gemini/sprint1/results/BOUNDARY/`）
- `REPORT.md`、`summary.csv`、`pairs.csv`（重点报 `PG-3T` vs `Simple_Scalar_Rule` 和 `PG-3T` vs `PG-3T_rigid` 的配对差异与 McNemar 检验）、`threshold_sensitivity.csv`、`metrics.json`、`tests.log`；
- `figures/boundary_ablation.png`（4 面板清晰展示：`B-Yaw` 偏航分流收益、`B-Shape` 纯形状分流收益、`B-Band` 0.50 阈值权衡曲线、`B-Comp` 柔顺门控省探触收益）。
- 完成后同步在 `SIMULATION_CLOSEOUT.md` 末尾补一行 `S1-Boundary` 索引，推送至 `origin/main` 停下验收。

---

### 4.15 【已验收 PASS】S1-Boundary（`9744d99`）与 Sprint 1 仿真阶段全面封账

> **验收日期**：2026-12-28 | **提交号**：`9744d99` | **验收结论**：**PASS（仿真阶段全面封账，立即冻结 Sprint 1，重心 100% 转入 Sprint 2 实机实验）**

#### 1. 工程与统计完整性核验
- **规模与复现性**：304 个全新留出初姿、941 条唯一动力学轨迹、1,824 条配对结果，目录体积 `2.18 MB`；全部 `168/168` Sprint 1 单测、`603/603` 原仓回归、`65/65` V70 专项测试全部通过，未改动既有 A1–A6、S1-Final、基线代码及操作手册。
- **路由分化率**：`PG-3T` 与 `Simple_Scalar_Rule` 产生 **`105/304`** 次真实分流，与 `PG-3T_rigid` 产生 **`84/304`** 次真实分流，彻底终结“复杂几何理论等价于三标量规则”的审稿质疑。

#### 2. 四大审稿防线套件核心实证结论（全部如实披露收益与权衡）
1. **B-Yaw（固定 $c=1.0, w=1.0, r=0.75$，仅变 $\epsilon_\theta$）**：
   - 小偏航组（$\pm 0.25^\circ$）：`PG-3T` 与标量规则一致选 T1，均为 `32/32/32/0` 零过载，无冗余探触；
   - 大偏航组（$\pm 1.50^\circ$）：标量规则死守 T1，`PG-3T` 将 `25/32` 切入 T2（其余 7 例因工作空间 $\pm 6^\circ$ 偏航截断保持 T1；离线核验无截断时为 `32/32` T2），**严格居中率 `S` 从 `20/32 (62.5%)` 跃升至 `29/32 (90.6%)`（净增 +9，McNemar `10/1`，`p = 0.01172`）**，同时保持 `32/32` P/N 零过载。
2. **B-Shape（完全相同 $c=0.8, w=1.0, r=2.30, \epsilon_\theta=\pm 1.75^\circ$，仅变 CAD 轮廓）**：
   - 标量规则对三种工件一律盲选 T2；`PG-3T` 仅靠非圆 CAD 轮廓将 `G2`（$\Phi=0.439$）切至 T3，而保留 `G4`（$\Phi=0.513$）与 `G5`（$\Phi=0.503$）在 T2；
   - 在 `G2` 上，**过载由 `5 → 1`（降低 80%）**、物理落座由 `27/32 → 31/32`（`p=0.125`）；代价是严格居中 `S` 由 `16 → 10`、中位节拍由 `7.38 s → 10.65 s`（典型安全-居中帕累托权衡，如实写入论文）。
3. **B-Band（填补 $\Phi \in [0.394, 0.575]$ 临界带，96 组配对）**：
   - 离线阈值扫描 $\tau \in \{0.40, 0.45, 0.50, 0.55, 0.60\}$ 表明：$\tau = 0.45 \to 0.50$ 将 `P` 由 `84 → 89`、`N` 由 `82 → 87`、过载由 `12 → 7`，同时 `S` 由 `55 → 50`；`0.50` 与 `0.55` 结果完全一致（`89/87/50/7`），证明预设阈值 `0.50` 位于稳定的安全-质量权衡平台（论文严禁宣称唯一最优）。
4. **B-Comp（固定 $c=0.8, w=1.0, \epsilon_\theta=\pm 0.25^\circ, r=0.85$，G2/G4/G5 共 48 例）**：
   - 标量规则与 `PG-3T_rigid` 全部被迫选 T2（1.00 次探触、中位 `7.70 s`）；**柔顺感知 `PG-3T` 全部放行 T1 零探触**，达成 **`48/48` 物理落座、`47/48` 无侧载（高于 T2 的 `45/48`）、0 过载、中位节拍缩短 `35.6%`（`7.70 s → 4.96 s`）**；代价是严格居中 `S` 为 `25/48` vs `28/48`（`p = 0.508`，其中 13/23 例失分发生在释放窗口后微滑移）。

#### 3. 封账指令
- **Sprint 1（A1–A6 + S1-Final + S1-Boundary）共 8 个里程碑全部 PASS 封账**，不再新增任何仿真实验（除非实机 B2 暴露 50 Hz 控制发散需激活延迟无源性条款）。
- **下一阶段唯一主线**：**Sprint 2 实机实验（`CODEX_EXECUTION_PLAN_SPRINT2_HARDWARE.md`）**，立即执行 **S2-B1.2（10 姿态慢速重力标定 + 60 s 伺服开启悬停噪声采集）**。









