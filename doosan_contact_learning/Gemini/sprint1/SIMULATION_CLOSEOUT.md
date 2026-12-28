# Sprint 1 仿真收官总账 · 非圆工件精密插装

**论文主张**　给定 CAD、视觉误差界与执行器捕获假设，公共动作认证可以识别无需探触的场景。超出该区域后，按居中命中倒角的几何概率，在单次力矩加权与多点覆盖探触间选择。在 192 个新初姿上，PG-3T 的 P/N/S 为 188/167/104，4 次过载。相对固定盲探，严格余量多达标 19 例，落座少 1 例，过载多 1 次。

[理论 V1.4](../theory_framework.md) · [执行及验收记录](../CODEX_EXECUTION_PLAN_SPRINT1.md) · [最终实验报告](results/FINAL/REPORT.md) · [主图](results/FINAL/figures/pg3t_heldout_benchmark.png)

## 全链条证据与论文插图索引

下表的提交号定位实验本身。各行的初姿、窗口、分支、格点与方法记录有不同分母，不能相加成独立试验总数。链接均相对本页，可按提交检出原始证据。

| 阶段与实验提交 | 样本口径 | 可引用的发现和边界 | 全部插图 | 数据与原报告 |
|---|---|---|---|---|
| A1 · [2d88e55](https://github.com/Dextor99/doosan_vf_admittance/commit/2d88e558c3f2bd15a86e90c9ea611aad8f14f6b8) | 1,960 条机理分离及定向重放记录 | 两组 D12 原超时各 18/18 落座，旧严格口径只达 9/18、3/18。降刚度、显式导纳及接触时间常数作用不同。最远成功点不可用作保证捕获半径。 | [间隙与捕获](results/A1/figures/capture_vs_gap.png) · [偏航与柔顺](results/A1/figures/yaw_vs_compliance.png) | [报告](results/A1/REPORT.md) · [逐条](results/A1/summary.csv) · [汇总](results/A1/metrics.json) |
| A2 · [2d382c6](https://github.com/Dextor99/doosan_vf_admittance/commit/2d382c61e3674c6f208d47f8694e4022e2bcccde) | 448 个前缀、3,136 条记录，主组 960 个在线分支 | 主组 P=491、S=338。去柱紧公差 128 个初姿中仅 M3 成功的 P/N/S 为 7/8/4，严格独胜全在 D 形。切角矩形没有复现相同优势。 | [内外约束与互补](results/A2/figures/decoupling_complementarity.png) | [报告](results/A2/REPORT.md) · [逐条](results/A2/summary.csv) · [配对](results/A2/complementarity_2x2.csv) · [汇总](results/A2/metrics.json) |
| A3 · [562350a](https://github.com/Dextor99/doosan_vf_admittance/commit/562350a0cf109609f890fc64c457b66666c136da) | 544 条反演核验，217 帧满足单点条件 | 定理 1 位置界覆盖 217/217，有限角界仅 41 帧。D 与切角矩形几何偏角中位数 36.53°、36.41°。G3 充分条件未分开任何帧，不能推广为物理不可辨识。 | [方位误差界](results/A3/figures/bearing_error_envelope.png) | [报告](results/A3/REPORT.md) · [反演](results/A3/inversion_audit.csv) · [误差分解](results/A3/error_decomposition.csv) · [覆盖](results/A3/coverage_comparison.csv) |
| A4 · [735dc8c](https://github.com/Dextor99/doosan_vf_admittance/commit/735dc8c4affd2dcb8ba5b740011b4309ca81e7ab) | 352 个分支条件，2,720 条方法记录 | CAD 联合反投影与公共动作 LP 可显式拒绝。F1、F2 各 352/352 退出。3.4 N 预载下单壁模型误排 37/128 个非圆初姿，回退成功不可归给认证。 | [融合与预载](results/A4/figures/fusion_comparison.png) | [报告](results/A4/REPORT.md) · [逐条](results/A4/summary.csv) · [配对](results/A4/pairs.csv) · [耗时](results/A4/timing.json) |
| A5 · [4cda27c](https://github.com/Dextor99/doosan_vf_admittance/commit/4cda27ce2041c2062b7193dbb38a3ed3e0b0d412) | 176 个预载点，每预算每求解器 7,392 个窗格组合，288 个闭环条件、2,304 条记录 | 定理 1b 消除非圆件 37 个误排与 21 个空集，面积仍保留 96.7%–99.6%。标定预算非圆相区 IV 仅 1/10,752。R3 的 F2 有 8/48 个 IV，其中 6 个联合集漏真值。 | [二维五相区](results/A5/figures/phase_diagram_2d.png) · [闭环](results/A5/figures/closed_loop_regimes.png) | [报告](results/A5/REPORT.md) · [多点](results/A5/multipoint_audit.csv) · [相图](results/A5/phase_grid.csv) · [闭环](results/A5/closed_loop_summary.csv) · [配对](results/A5/closed_loop_pairs.csv) |
| A6 · [73756db](https://github.com/Dextor99/doosan_vf_admittance/commit/73756db9b554abfff545fb9b2ac89e9e6f356414) | 256 个配对条件、1,792 条闭环、2,444 个探触步 | C0 零探触 64/64。H1 的 F2 有 110 个直入、2 个 IV、16 个拒绝，另有 16 例入深上界误排。H2 的 F2 无 IV，盲探使过载从视觉的 35 次降到 5 次。定理 3 的保真与步数界需附加条件。 | [七法对照](results/A6/figures/gsp_comparison.png) · [雕琢曲线](results/A6/figures/set_carving_progress.png) | [报告](results/A6/REPORT.md) · [终点](results/A6/summary.csv) · [探触](results/A6/probe_trace.csv) · [配对](results/A6/pairs.csv) |
| S1-Final · [296e6c6](https://github.com/Dextor99/doosan_vf_admittance/commit/296e6c6b698bc18337d09c8ccf5a817362031c06) | A6 256 个既有条件 + 192 个新初姿 × 5 路独立仿真，合计 448 个条件、320 个不同初姿 | 三层在留出集各占 64 例。P/N/S 为 188/167/104，盲探为 189/163/85。两次零探触在释放后丢失严格余量。 | [PG-3T 六指标主图](results/FINAL/figures/pg3t_heldout_benchmark.png) | [报告](results/FINAL/REPORT.md) · [终点](results/FINAL/summary.csv) · [路由](results/FINAL/routing_audit.csv) · [配对](results/FINAL/pairs.csv) · [耗时](results/FINAL/timing.json) · [汇总](results/FINAL/metrics.json) |

## Section III · 接触、感知和捕获条件

1. **引理 1 和定理 1**　先按旋转参考点和有效啮合长度扣除微倾角扫掠损失，再从已知高度模式、法向力和测量预算计算位置半径 ρ。只有 ρ 小于最小作用半径时才能给有限方位角界。A3 要将接触点方位、非圆几何偏角和纠偏误差分图或分列。轻触时 ρ 随轴向力减小而放大。
2. **定理 1b**　多点合力矩对应法向力加权压心，可能悬在槽腔中。A4 的单壁裁剪在此处失效。A5 用相容边界的凸包外包恢复非圆件覆盖，但跨高度或多模式承载仍可能破坏假设。域保真与域收缩需同时报告。
3. **定理 2 与注 3.1**　先在偏航区间取最坏支撑，确认直壁交集非空，再加共同捕获集，并与有限纠偏行程求交。由此得到条件性充分内界。A1 的允许柔顺位移不等同于保证捕获。A5 的单壁切向不可观限制了仅一个平触窗口能恢复的公共动作。

## Section IV · 相图驱动的三层执行器

**命题 3 的输入与分流**　[在线代码](src/s1_final_policy.py) 只读取工装 CAD、倒角、视觉估计及误差界和已到达观测。调平后以直壁共同可行域和半径 min(0.5, 倒角宽度/2) mm 进行门控。通过则不探触。未通过时在偏航区间对倒角入口与视觉误差盘的交面积比积分。[几何实现](src/s1_final_geometry.py) 使用精确圆弧面积与复合求积。以 0.50 为固定分界，高侧单触后按反演半径加权，低侧最多四次试探。三角覆盖在触及倒角或进入直壁时原地切换导纳，四次皆平顶则在最深点下插。各层均使用 0.25 N 死区、4.05 s 下插及同一保护。

**A6 的反例为何改变架构**　平顶补集分解的几何恒等式与受载状态的保真是两个问题。H1 的 F2 有 180/181 次倒角观测横移超过原估计 0.15 mm，16 次原参考真位姿排除均来自入深上界。H2 缩紧后名义单边仅剩 0.50 mm。有限步最优覆盖数也不自动给出最大片中心贪心的步数上界。PG-3T 保留先验认证，超界时允许单触融合与覆盖点接管。后两层的闭环表现属于经验验证，缺少最坏情况无碰撞保证。

## Section V · 盲测、复现与主图解读

**终点定义**　P 是物理落座，N 还要求释放前无侧载，S 要求 P 和释放前后均满足实际工装余量。S 与 N 互不替代。A1 保留当时的 evaluate() 以做历史对比，A2 起以具体几何评分。A2 的 M4 是离线选优，A4 起 M4 指在线定理 1 加权。相区 IV 的经验互补、求解器认证和实测直入须分别计数。

| PG-3T 样本 | n | P | N | S | 过载 | 探触均值 | 周期中位数 s | Tier 1/2/3 |
|---|---:|---:|---:|---:|---:|---:|---:|---|
| A6 已知条件 | 256 | 249 | 239 | 152 | 7 | 1.16 | 7.70 | 64/128/64 |
| B1 非对称五边形 | 96 | 95 | 80 | 48 | 1 | 1.15 | 7.69 | 32/32/32 |
| B2 中间参数 | 96 | 93 | 87 | 56 | 3 | 1.14 | 7.69 | 32/32/32 |
| 留出合计 | 192 | 188 | 167 | 104 | 4 | 1.14 | 7.69 | 64/64/64 |
| 全部条件 | 448 | 437 | 406 | 256 | 11 | 1.15 | 7.70 | 128/192/128 |

![PG-3T 在 448 个条件上的六项结果](results/FINAL/figures/pg3t_heldout_benchmark.png)

- **分母与独立性。** 已知集 A 的 256 个条件用来检验固定规则能否统一复现三类分支。泛化证据仅来自留出集 B 的 192 个独立初姿。G5 与中间参数各 96 个，采用种子 270217、270218。A6 的重复初姿用成组交换检验评估敏感性。配对表按 P/N/S/过载分别计算，未作多重校正。
- **主图可用表述。** 合并 448 个条件时，PG-3T 的 N、S 均为五种共同方法最高，盲探的 P 更高且过载更少，视觉单次下插最快。按 P/N/S 越高越好、过载/周期中位数/平均探数越低越好，五种方法均未被其他单一方法支配。留出集对盲探的 S 为 25 对 6 个单方成功，双侧精确 McNemar p=0.000878。P、N 的 p 分别为 1、0.424。对单触 M4 则多 25 个 P，p=5.96×10⁻⁸。
- **不应写成保证的结果。** 留出集四次过载中有一次来自 M4 加权，三次来自四个覆盖点都未进入后的最深点下插。首步串行决策 P95 为 26.7 ms（合并条件），超过 20 ms。 U1 的 16 和 18 号 G5 在释放后跌破余量阈值，说明 Tier 1 的几何证书没有涵盖全部动态释放误差。刚柔门控在本批未发生分层差异，66 个轨迹哈希发生变化，未改变任何一例的 P/N/S 或过载判定。命题 3 的先验依赖误差分布，实测相机噪声、真实夹持刚度与 50 Hz 实机稳定性均未在此验证。
- **复现入口。** 见 [最终报告 §1](results/FINAL/REPORT.md)、[动力学入口](src/s1_final_run.py)、[轨迹配对与重放](src/s1_final_archive.py)、[公开表格复算](src/s1_final_evidence.py)、[单测](tests/test_s1_final.py) 和 [回归日志](results/FINAL/tests.log)。本账在 S1-Final 冻结，未执行 Sprint 2 硬件任务。
- **[S1-Boundary 独立边界验证](results/BOUNDARY/REPORT.md)**　304 个新初姿，覆盖偏航、CAD 形状、覆盖指数临界带与柔顺门控，单列统计，原 448 例总账不变。
