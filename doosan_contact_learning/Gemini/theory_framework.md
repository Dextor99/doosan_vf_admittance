# Track A：核心数学理论框架（可直接用于论文 Section III–IV）

> **文档性质**：**V1.4 仿真收官定稿版**（已完整纳入 S1-A1～A6 全部正/负实证结果）。以**引理 1 + 定理 1/1b（多点压心反演）→ 定理 2（柔顺感知精度二维相图）→ 命题 3（基于精确漏斗命中概率 $p_{\text{hit}}^{\text{exact}}$ 的相图驱动三层执行架构 `PG-3T`）**构成主论文完整理论主线，待 S1-Final 留出泛化盲测与 Sprint 2 实机验证后直接成稿；第 4 节（50 Hz 延迟无源性）保持为条件启用扩展。  
> **目标期刊**：IEEE RA-L / IEEE T-ASE / IEEE T-MECH（中科院一二区）  
> **建议英文题目**：*Compliance-Aware Perception Accuracy Bounds and Vision–Force Decision Making for Precision Assembly of Non-Circular Parts*  
> **建议中文题目**：面向非圆件精密装配的柔顺感知精度界与视觉力觉协同决策

---

## 0. 理论架构总览（主线两定理 + 决策命题 + 一项条件启用控制扩展）

本框架以**引理 1 + 定理 1/1b + 定理 2 + 命题 3（`PG-3T` 相图驱动三层执行架构）**为论文核心主线，逻辑严密地串联全部实证结果：
1. **感知与接触边界（引理 1 + 定理 1/1b）**：解析推导 3D 倾角损失、非圆几何偏角、最小预载定律与非凸外槽多点压心 Carathéodory 反投影；
2. **相图与硬集合天花板（定理 2 + A5/A6 实证边界）**：解析画出跨工件二维 $(\epsilon_{t,V}, \epsilon_{\theta,V})$ 柔顺感知精度相图，并定量证明**为何纯最坏情况集合控制仅在相区 II 零探触认证中表现完美，而在相区 V（多点压心跨腔 + 切向不可观 + 受载弹性横移）中会过度保守**；
3. **无调参三层分流架构（命题 3：`PG-3T`）**：依据定理 2 认证与第一性原理倒角漏斗命中概率 $p_{\text{hit}}^{\text{exact}}$ 在线切换 Tier 1（零探触认证）/ Tier 2（单触定理 1 加权融合）/ Tier 3（覆盖数多触 + 倒角原地导纳接管）。

```mermaid
flowchart LR
  T1["定理 1 & 1b：多点压心反演界<br/>36.5° 几何偏角 + 最小预载定律"] --> T2["定理 2：柔顺感知精度二维相图<br/>(精准预测跨工件 II/V 边界)"]
  T2 -->|"Tier 1 (相区 II)：视觉已认证"| L1["0 次探触直放 (最快节拍 / 0% 误放行)"]
  T2 -->|"Tier 2 (相区 V 且 p_hit ≥ 50%)"| L2["1 次轻触 + 定理 1 半径加权 M4<br/>+ 0.25 N 死区 XY 导纳"]
  T2 -->|"Tier 3 (相区 V 且 p_hit < 50%)"| L3["覆盖数引导多点慢速轻触<br/>+ 倒角原地导纳接管 (暴降过载)"]
```

| 现有痛点（V7.0 / 文献局限） | 本理论框架的针对性改进 |
|---|---|
| V7.0 采用 2D 刚体零渗透 + 16 点离散假设，一加 ±0.5° 倾角或连续误差即崩盘（`height` 8/48，D11/D13 退化为 0/48） | 引入 **3D 微倾角扫描损失引理** + **区分刚体可行域与物理柔顺捕获域的条件性理论** + **固定模式/偏航下的连续凸优化** |
| 固定经验力矩方向阈值（25°/15°）在倾斜组失效（D12 最大偏角 35.72°） | 从库仑摩擦锥与 6D 传感噪声 $(\epsilon_f,\epsilon_\tau)$ **解析导出保守误差上界 $\rho_m(\tilde{w})$**，并**显式区分接触点方位与非圆纠偏方向的几何偏角** |
| 已有方案未明确区分“允许柔顺位移”与“保证捕获位移”，且缺少有限纠偏行程约束 | 定理 2 显式引入**保证捕获集合 $\mathcal{D}_{\text{cap}}$**、**有限行程 $\|u\|_2\le s_{\max}$** 及**偏航求交与柔顺扩张的不可交换性（充分内界）** |

---

## 1. 坐标系、几何与 3D 微倾角约束模型

### 1.1 坐标系与物理符号约定（严格与 `assembly_lab` 一致）

- **槽坐标系 $\{H\}$**：原点位于槽底中心（或标称装配基准中心），$+z_H$ 指向**垂直槽底向上（退离方向）**，故插装推进沿 $-z_H$，底板/槽口支承法向接触力满足 $f_z > 0$。
- **工件刚体截面**：紧致平面集合 $\mathcal{P} \subset \mathbb{R}^2$（不限于圆形，涵盖 D 形、切角矩形、带键槽凸多边形等）。若工件含中心内孔（如当前 D 件 Ø50 孔配中心导向柱），可表示为内外两组凸半空间约束的联合集合，此处先以凸多边形外槽写出通式，内孔-中心柱约束以完全对偶形式并入（见注 1.1）。
- **直壁槽腔 $\mathcal{H}(c)$**：
  $$\mathcal{H}(c) = \left\{ p \in \mathbb{R}^2 : n_i^\top p \le b_i + c,\; i = 1, \dots, m \right\}, \qquad \|n_i\|_2 = 1,$$
  其中 $n_i$ 为第 $i$ 条直壁的单位外法向，$b_i$ 为零间隙标称截距，$c > 0$ 为单边法向间隙。
- **6-DOF 相对位姿误差**：
  $$x = (t, \theta, z, \psi), \qquad t = [x, y]^\top \in \mathbb{R}^2,\; \theta \in (-\pi, \pi],\; \psi = [\alpha, \beta]^\top \in \mathbb{R}^2,$$
  其中 $(t,\theta)$ 为平面横向偏移与绕 $z_H$ 偏航，$\psi=[\alpha,\beta]^\top$ 为小横滚/俯仰倾角，满足 $\|\psi\|_2 \le \epsilon_\psi$（来自夹持偏心与工装平面度误差）。
- **高层纠偏指令**：$a = (u, \phi) \in \mathcal{A}_u \times \mathcal{A}_\phi \subset \mathbb{R}^2 \times \mathbb{R}$（同时底层支持高位调平指令 $\psi_{\text{cmd}} = 0$）。

### 1.2 引理 1（3D 微倾角投影间隙损失界）

> **引理 1（3D Tilt Clearance Loss）**：设工件进入直壁段的有效轴向啮合高度跨度为 $L_{\text{eng}} > 0$，旋转参考中心取啮合段中点（若旋转中心偏离中点距离为 $z_0$，则最大端面臂长由 $\frac{L_{\text{eng}}}{2}$ 替换为 $\frac{L_{\text{eng}}}{2}+|z_0|$）。相对槽轴存在小倾角 $\psi = [\alpha, \beta]^\top$（$\|\psi\|_2 \le \epsilon_\psi \ll 1$）。记二维旋转矩阵 $S = \begin{bmatrix}0 & 1 \\ -1 & 0\end{bmatrix}$。则在轴向跨度 $L_{\text{eng}}$ 内，工件横截面沿第 $i$ 条壁面法向 $n_i$ 的 3D 投影外扩量满足：
> $$\Delta_{\text{tilt},i}(\psi, L_{\text{eng}}) = \left(\frac{L_{\text{eng}}}{2}+|z_0|\right) \big| n_i^\top S \psi \big| + \mathcal{O}\big(R_{\max}\epsilon_\psi^2\big) \;\le\; \left(\frac{L_{\text{eng}}}{2}+|z_0|\right)\sin\epsilon_\psi + \frac{R_{\max}}{2}\epsilon_\psi^2 =: \Delta_{\text{tilt}}(\epsilon_\psi, L_{\text{eng}}),$$
> 其中 $R_{\max} = \max_{p\in\mathcal{P}}\|p\|_2$ 为截面最大半径。**注意**：绕插入轴的偏航角 $\theta$ 造成的投影变化由截面的方向支撑函数 $h_{\mathcal{P}}(R_\theta^\top n_i)$ 单独精确刻画，不与轴向倾角损失混算。

**证明要点**：对工件上高度差为 $\Delta z \in [-\frac{L_{\text{eng}}}{2}, \frac{L_{\text{eng}}}{2}]$ 的任意点 $q = [p^\top, \Delta z]^\top$，小角旋转矢量 $\delta\omega = [\alpha, \beta, 0]^\top$ 引起的一阶水平位移为 $\delta\omega \times [0,0,\Delta z]^\top = \Delta z[\beta, -\alpha, 0]^\top = \Delta z\, S\psi$；二阶余弦缩减与垂直项对截面半径的影响不超过 $\frac{1}{2}R_{\max}\|\psi\|_2^2$。沿法向 $n_i$ 取上下端最大投影即得上式。$\square$

**物理意义（直接解释 `height` 实验现象）**：
取当前 D 件槽深 $L_{\text{eng}} = 20\text{ mm}$，即使仅存在 $\epsilon_\psi = 1^\circ$（$0.01745\text{ rad}$）的未调平倾角，也会消耗约 $0.175\text{ mm}$（双端累计达 $0.349\text{ mm}$）的有效法向间隙——在 $0.3\text{ mm}$ 紧公差下直接吞噬全部间隙！这从理论上定量解释了为何高位调平（压缩 $\epsilon_\psi$）在 `height` 实验中带来了最显著的成功率提升。

---

## 2. 定理 1：含摩擦锥与 6D 传感噪声的多接触模式力矩可辨识定理

### 2.1 接触力学与观测模型

设装配接近/探触阶段可能发生的离散接触模式集合为 $\mathcal{M} = \{1, \dots, M\}$（例如对带导向柱的 D 形件：$m=1$ 为**内孔-中心柱端接触**，$m=2$ 为**外轮廓-槽口边缘接触**，$m=3$ 为**底面接触**）。

在模式 $m$ 下，接触点位于已知参考高度带 $r_z \in [\hat{z}_m - \delta z_m,\; \hat{z}_m + \delta z_m]$（相对于力矩换算参考点 $O_T$，如工件几何中心或 TCP）及该模式对应的平面接触边界集合 $\mathcal{R}_m \subset \mathbb{R}^2$ 上。传感器在 $O_T$ 处测得经静态重力/零偏补偿后的广义力螺旋为：
$$\tilde{w} = \begin{bmatrix}\tilde{f} \\ \tilde{\tau}\end{bmatrix} = \begin{bmatrix}f \\ r_c \times f\end{bmatrix} + \begin{bmatrix}\eta_f \\ \eta_\tau\end{bmatrix}, \qquad \|\eta_f\|_2 \le \epsilon_f,\quad \|\eta_\tau\|_2 \le \epsilon_\tau,$$
其中真实接触力满足库仑摩擦锥约束：
$$f \in \mathcal{K}(\nu_c, \mu) = \left\{ f \in \mathbb{R}^3 : f^\top \nu_c \ge 0,\; \|(I - \nu_c\nu_c^\top)f\|_2 \le \mu (f^\top \nu_c) \right\}.$$

针对每个候选模式 $m$，利用名义接触高度 $\hat{z}_m$ 构造平面接触点反演估计量（当 $\tilde{f}_z > \epsilon_f$ 时）：
$$\hat{r}_\perp^{(m)}(\tilde{w}) := \frac{1}{\tilde{f}_z}\left(\begin{bmatrix}-\tilde{\tau}_y \\ \tilde{\tau}_x\end{bmatrix} + \hat{z}_m \tilde{f}_\perp\right), \qquad \tilde{f}_\perp := \begin{bmatrix}\tilde{f}_x \\ \tilde{f}_y\end{bmatrix}.$$

### 2.2 定理 1（单点接触非渐近保守误差上界、模式可分充分条件与几何偏角映射）

> **定理 1（Conservative Multi-Mode Contact Wrench Error Bound & Separability）**：  
> 设真实接触为单点接触且发生在模式 $m$、真实接触点为 $r_c = [r_\perp^\top, r_z]^\top$（$r_\perp \in \mathcal{R}_m,\; |r_z - \hat{z}_m| \le \delta z_m$），垂直力读数满足 $\tilde{f}_z > \epsilon_f$。定义模式 $m$ 下的**接触点反演保守误差上界半径**（非渐近最坏上界，不声称为最紧精确界）：
> $$\rho_m(\tilde{w}) := \frac{\epsilon_\tau + \big(|\hat{z}_m| + R_{\max,m}\big)\epsilon_f + \delta z_m \big(\|\tilde{f}_\perp\|_2 + \epsilon_f\big)}{\tilde{f}_z},$$
> 其中 $R_{\max,m} = \sup_{r \in \mathcal{R}_m}\|r\|_2$。则下列四个结论成立：
>
> 1. **（单点接触点位置保守覆盖上界）** 无需线性化近似，真实平面接触点必落在半径为 $\rho_m(\tilde{w})$ 的观测球内：
>    $$\big\|\hat{r}_\perp^{(m)}(\tilde{w}) - r_\perp\big\|_2 \le \rho_m(\tilde{w}).$$
>    （*多点同时接触注记*：若同一瞬间发生多点接触，等效作用中心位于各接触点的力加权凸包内，须通过力矩-接触几何一致性校验或实验 A3 误差分解单独核查。）
> 2. **（接触点方位角保守上界）** 若 $R_{\min,m} := \inf_{r\in\mathcal{R}_m}\|r\|_2 > \rho_m(\tilde{w})$，则反演**接触点方位角** $\hat{\varphi}_{c,m} = \operatorname{atan2}(\hat{r}_y^{(m)}, \hat{r}_x^{(m)})$ 相对真实接触点方位角 $\varphi_c$ 的误差满足：
>    $$|\hat{\varphi}_{c,m} - \varphi_c| \le \alpha_m(\tilde{w}) := \arcsin\!\left(\frac{\rho_m(\tilde{w})}{R_{\min,m}}\right).$$
> 3. **（接触点方位 $\to$ 真实纠偏方向的非圆几何映射）** 记理想平移纠偏方向角为 $\varphi_{\text{corr}} = \operatorname{atan2}(-t_y, -t_x)$。对**轴对称圆形内孔-中心柱**单点接触，几何上恒有 $\varphi_c = \varphi_{\text{corr}}$；但对**非圆外轮廓（如 D 形、切角矩形）**，接触发生在多边形顶点或斜边上，真实接触点方位与理想纠偏方向存在由轮廓几何决定的固有偏角 $\Delta\varphi_{\text{geom}}(x, \mathcal{P}, m) := \operatorname{wrap}(\varphi_c - \varphi_{\text{corr}})$。因此，直接用反演接触点方位作为纠偏方向时，总纠偏方向误差上界为：
>    $$|\hat{\varphi}_{c,m} - \varphi_{\text{corr}}| \le \alpha_m(\tilde{w}) + \big|\Delta\varphi_{\text{geom}}(x, \mathcal{P}, m)\big|.$$
>    这意味着**对非圆工件不能直接把接触点方位等同于纠偏方向**，而应将球 $\mathcal{B}(\hat{r}_\perp^{(m)}, \rho_m(\tilde{w}))$ 经由零件 CAD 接触边界反投影回状态空间 $(t,\theta)$ 形成力觉相容集 $\mathcal{X}_{F,m}(\tilde{w})$。
> 4. **（双模式严格可分离的充分条件）** 给定两种接触模式 $m_1, m_2 \in \mathcal{M}$，记高度差引起的摩擦-力臂平移向量为 $s_{12}(\tilde{w}) := (\hat{z}_{m_1} - \hat{z}_{m_2})\frac{\tilde{f}_\perp}{\tilde{f}_z}$。若观测满足：
>    $$\operatorname{dist}\!\Big(\mathcal{R}_{m_1},\; \mathcal{R}_{m_2} + s_{12}(\tilde{w})\Big) > \rho_{m_1}(\tilde{w}) + \rho_{m_2}(\tilde{w}),$$
>    则单帧 6D 力螺旋**充分保证**两模式在当前保守误差模型下严格可分（至多一个模式相容）。**严谨声明**：若上述不等式不成立（两模式误差包络重叠），仅表明**单帧最坏保守判据无法排除歧义**，不能据此断言物理上一定不可辨识；在线安全策略须对全部相容模式取交集求公共动作 $u \in \bigcap_{m\in\mathcal{M}_{\text{cons}}}\mathcal{U}_m$，禁止仅挑选最有利模式。

**证明**：  
由叉乘定义 $\tau = r_c \times f$ 得 $[-\tau_y, \tau_x]^\top = f_z r_\perp - r_z f_\perp$。代入 $\tilde{\tau} = \tau + \eta_\tau$ 与 $\tilde{f} = f + \eta_f$，做精确恒等变形：
$$\begin{aligned}
\tilde{f}_z \big(\hat{r}_\perp^{(m)}(\tilde{w}) - r_\perp\big)
&= \begin{bmatrix}-\tilde{\tau}_y \\ \tilde{\tau}_x\end{bmatrix} + \hat{z}_m \tilde{f}_\perp - \tilde{f}_z r_\perp \\
&= (f_z - \tilde{f}_z) r_\perp + (\hat{z}_m - r_z) f_\perp + \begin{bmatrix}-\eta_{\tau,y} \\ \eta_{\tau,x}\end{bmatrix} + \hat{z}_m \eta_{f,\perp} \\
&= -\eta_{f,z} r_\perp + (\hat{z}_m - r_z)(\tilde{f}_\perp - \eta_{f,\perp}) + \begin{bmatrix}-\eta_{\tau,y} \\ \eta_{\tau,x}\end{bmatrix} + \hat{z}_m \eta_{f,\perp}.
\end{aligned}$$
两边取欧几里得范数，利用三角不等式与 $\|\eta_f\|_2 \le \epsilon_f, \|\eta_\tau\|_2 \le \epsilon_\tau, |r_z-\hat{z}_m|\le \delta z_m, \|r_\perp\|_2 \le R_{\max,m}$，并除以 $\tilde{f}_z > 0$，即得结论 1。结论 2 由半径为 $\rho_m$ 的圆盘相对原点距离至少为 $R_{\min,m}$ 时的切线张角直接得出。结论 3 注意到 $\hat{r}_\perp^{(m_1)} - \hat{r}_\perp^{(m_2)} = s_{12}(\tilde{w})$，若存在 $r_1 \in \mathcal{R}_{m_1}, r_2 \in \mathcal{R}_{m_2}$ 同时满足 $\|\hat{r}_\perp^{(m_1)}-r_1\|_2 \le \rho_{m_1}$ 且 $\|\hat{r}_\perp^{(m_2)}-r_2\|_2 \le \rho_{m_2}$，由三角不等式必有 $\|r_1 - (r_2 + s_{12})\|_2 \le \rho_{m_1} + \rho_{m_2}$，与假设矛盾。$\square$

**对 Doosan 实机与既有实验的直接指导价值**：
- **取代任意手调阈值**：此前代码中拍脑袋写的 `25°` 或事后调出的 `15°` 方向容差，现在完全由 XJC 实测噪声界 $(\epsilon_f, \epsilon_\tau)$ 与当前法向接触力 $\tilde{f}_z$ 自动算出精确上界 $\alpha_m(\tilde{w})$；
- **量化最小探触载荷（Probing SNR Law，S1-A3 实证）**：在 Doosan XJC 静态残差 $\epsilon_f \approx 0.15\text{ N}$、$\epsilon_\tau \approx 0.01\text{ N}\cdot\text{m}$、力臂 $R \approx 25\text{ mm}$ 下，轻触（$0.5\text{ N}$）仅给出 $\rho \approx 35\text{–}42\text{ mm}$；将首触预载受控提升至 $\tilde{f}_z \approx 3.4\text{–}4.5\text{ N}$ 并辅以多帧稳态均值降噪，方可使 $\rho$ 缩小约 6–15 倍进入毫米级定位区。
- **根治非圆件力臂误导与多点接触误排（S1-A3/A4 实证）**：S1-A3 证实纯非圆外槽的几何偏角 $|\Delta\varphi_{\text{geom}}|$ 中位数高达 `36.4°–36.5°`（单点可达 `141°`），证明必须使用 CAD 边界反投影；而 S1-A4 进一步暴露：平底工件在 `3.4 N` 预载下贴平外槽会产生多点接触，需要下面的**定理 1b** 补齐非凸支承面的压心凸包理论。

### 2.3 定理 1b（平面多点接触的压心反演界与非凸外槽 Carathéodory 反投影）

S1-A4 发现：单点接触窗口上定理 1 单壁反投影真值保留率为 **`42/42`（100%）**；但在 `3.4 N` 预载下，全部 **`37/37` 例误排**均发生在多点接触（$\ge 2$ 接触点），哪怕工件几乎无侧滑（`xy_shift = 0.02–0.04 mm`）且稳居槽顶平面（`z = 39.92–40.00 mm`）。其根本力学原因在于**凸支承面与非凸支承面的本质区别**：

> **定理 1b（Multi-Point Planar CoP Bound & Carathéodory Non-Convex Rim Back-Projection）**：  
> 设平底工件在位姿 $(t, \theta)$ 下于标称平面 $r_{z,k} \in [\hat{z}_m - \delta z_m,\; \hat{z}_m + \delta z_m]$ 上发生任意 $K \ge 1$ 个同时接触点 $q_1,\dots,q_K \in \mathcal{R}_m$，各点法向接触力满足 $f_{z,k} \ge 0$、$\sum_{k=1}^K f_{z,k} = f_z > 0$，且局部摩擦力满足库仑摩擦锥 $\|f_{\perp,k}\|_2 \le \mu f_{z,k}$。定义法向力加权压心（Center of Pressure, CoP）$q_{\text{CoP}} := \frac{1}{f_z}\sum_{k=1}^K f_{z,k} q_k \in \operatorname{conv}(\mathcal{R}_m)$。当 $\tilde{f}_z > \epsilon_f$ 时：
>
> 1. **（含内摩擦抵消的多点压心保守上界）** 即使多点切向摩擦力在合力中相互抵消（$\sum_k\|f_{\perp,k}\|_2 > \|f_\perp\|_2$），真实压心仍严格满足：
>    $$\big\|\hat{r}_\perp^{(m)}(\tilde{w}) - q_{\text{CoP}}\big\|_2 \;\le\; \rho_m^{\text{mp}}(\tilde{w}) := \frac{\epsilon_\tau + \big(|\hat{z}_m| + R_{\max,m}\big)\epsilon_f + \delta z_m\,\mu\big(\tilde{f}_z + \epsilon_f\big)}{\tilde{f}_z}.$$
>    （若单点接触则与定理 1 上界取小者仍有效；在 $\delta z_m \approx 0.5\text{ mm}, \mu \approx 0.18$ 时，多点高度-摩擦项 $\delta z_m \mu \approx 0.09\text{ mm}$，几乎不放大半径却严格覆盖任意多点内摩擦抵消。）
> 2. **（凸支承面不变性 vs 非凸槽口跨腔效应）**
>    - 对**凸支承面**（如中心导向柱顶面 $\mathcal{S}_{\text{post}} = \mathcal{B}(0, R)$），因凸集对凸组合封闭，任意多点接触压心仍满足 $t + R(\theta)q_{\text{CoP}} \in \mathcal{S}_{\text{post}}$，单点反投影条件自动对多点接触保持严格有效。
>    - 对**非凸外槽顶面** $\mathcal{S}_{\text{rim}} = \mathbb{R}^2 \setminus \operatorname{int}(\mathcal{H})$，记第 $j$ 条槽壁上的工件悬挑接触区为 $\mathcal{C}_j(t,\theta) := \{q \in \mathcal{P} : n_j^\top (t + R(\theta)q) \ge b_j\}$。任意多点接触的真实压心必满足 $q_{\text{CoP}} \in \operatorname{conv}\big(\bigcup_{j=1}^m \mathcal{C}_j(t,\theta)\big)$，而**不必**落入任何单条槽壁 $\mathcal{C}_j$（双壁/转角接触时压心可跨腔悬空落在 $\operatorname{int}(\mathcal{H})$ 内）。
> 3. **（Carathéodory 连续无采样外包分解）** 由二维 Carathéodory 定理，任意 $q_{\text{CoP}} \in \operatorname{conv}(\bigcup_{j=1}^m \mathcal{C}_j)$ 均可由至多 3 个支承点凸组合而成，故必存在壁面子集 $\mathcal{J} \subseteq \{1,\dots,m\}$（$1 \le |\mathcal{J}| \le 3$）同时满足：
>    - **同时悬挑条件（精确线性半空间交集）**：对所有 $j \in \mathcal{J}$，
>      $$n_j^\top t \;\ge\; b_j - h_{\mathcal{P}}(R_\theta^\top n_j),$$
>      记该交集裁剪先验平移域后的凸多边形为 $T_{\mathcal{J}}$（空集即剪除，对向壁在偏航限内自然为空）；
>    - **压心凸包相容条件**：若 $|\mathcal{J}| = 1$（$\mathcal{J}=\{j\}$）直接采用更紧的单壁裁剪 $n_j^\top t \ge b_j - \max_{q \in \mathcal{P}\cap\mathcal{B}(\hat{q},\rho^{\text{mp}})} n_j^\top R(\theta)q$；若 $|\mathcal{J}| \in \{2, 3\}$，定义各壁在 $T_{\mathcal{J}}$ 上的最大可能悬挑带 $U_j(T_{\mathcal{J}}) := \{q \in \mathcal{P} : n_j^\top R(\theta)q \ge b_j - \max_{t\in T_{\mathcal{J}}} n_j^\top t\}$，必有
>      $$\operatorname{dist}\!\left(\hat{r}_\perp^{(\text{rim})}(\tilde{w}),\; \operatorname{conv}\!\left(\bigcup_{j\in\mathcal{J}} U_j(T_{\mathcal{J}})\right)\right) \;\le\; \rho_{\text{rim}}^{\text{mp}}(\tilde{w}).$$
>    对所有通过检验的子集 $\mathcal{J}$ 取连续凸分片 $T_{\mathcal{J}}$ 的并集，即构成任意多点平底接触的**严格、连续、无平移采样的外包相容集 $\mathcal{X}_{F,\text{rim}}^{\text{mp}}(\tilde{w})$**（对 $m \le 6$ 边形至多检验 $\binom{6}{1}+\binom{6}{2}+\binom{6}{3}=41$ 个子集，其中绝大多数对向壁组合在第一步即为空）。

**证明要点**：由 $\tau = \sum_k r_{c,k} \times f_k$ 得 $[-\tau_y,\tau_x]^\top = f_z q_{\text{CoP}} - \hat{z}_m f_\perp + \sum_k(\hat{z}_m - r_{z,k})f_{\perp,k}$。利用 $\|q_{\text{CoP}}\|_2 \le R_{\max,m}$ 与 $\sum_k \|f_{\perp,k}\|_2 \le \mu \sum_k f_{z,k} = \mu f_z \le \mu(\tilde{f}_z+\epsilon_f)$，沿定理 1 同一恒等变形取范数即得结论 1。结论 2 由凸集封闭性直接得出。结论 3 由 $\mathbb{R}^2$ 上 Carathéodory 定理（任意凸包内点为至多 $2+1=3$ 个原集合点的凸组合）及单调包含关系 $\mathcal{C}_j(t,\theta) \subseteq U_j(T_{\mathcal{J}})$（$\forall t \in T_{\mathcal{J}}$）直接得出。$\square$

---

## 3. 定理 2：柔顺捕获可行域、临界感知精度与视觉-力觉互补相图

### 3.1 构型空间与柔顺捕获映射（解决 V7 刚体过保守缺陷）

固定偏航角 $\theta$、单边间隙 $c$ 与微倾角界 $\epsilon_\psi$，定义计入 3D 倾角损失后的**直壁安全构型多面体**：
$$\mathcal{Q}(\theta; c) := \left\{ q \in \mathbb{R}^2 : n_i^\top q \le s_i(\theta; c),\quad i=1,\dots,m \right\},$$
其中有效截距为：
$$s_i(\theta; c) := b_i + c - h_{\mathcal{P}}(R_\theta^\top n_i) - \Delta_{\text{tilt},i}(\epsilon_\psi, L_{\text{eng}}), \qquad h_{\mathcal{P}}(v) := \max_{p\in\mathcal{P}} v^\top p.$$

> **注 1.1（内孔-中心柱联合约束）**：若工件同时具有中心圆孔（半径 $r_{\text{bore}}$）与中心柱（半径 $r_{\text{post}}$，径向间隙 $c_{\text{in}} = r_{\text{bore}} - r_{\text{post}}$），只需向 $\mathcal{Q}(\theta; c)$ 中追加欧几里得球约束 $\|q\|_2 \le c_{\text{in}} - \Delta_{\text{tilt}}(\epsilon_\psi, L_{\text{post}})$（凸集合，SOCP 直接支持，无需 48 边形近似！）。

**引入物理保证捕获集合 $\mathcal{D}_{\text{cap}}$（严格区分“最大允许柔顺位移”与“保证捕获能力”）**：  
设底层柔顺控制器参数为 $\pi = (K_d, D_d, v_z)$、摩擦系数为 $\mu$、倒角参数为 $(w_{\text{ch}}, \gamma)$。需要严格区分两个物理量：
1. **最大允许导纳位移上界 $r_{\text{adm}}(\mu, k_\perp)$**：在无自锁滑动（$\mu < \cot\gamma$）和侧向力限 $F_{\perp,\max}$ 下，机构最多能被动偏移的几何/力限上界：
   $$r_{\text{adm}}(\mu, k_\perp) = \begin{cases}
   \min\!\left(w_{\text{ch}},\; \dfrac{F_{\perp,\max}}{k_\perp}\cdot \dfrac{1 - \mu\tan\gamma}{1 + \mu\cot\gamma}\right), & \mu < \cot\gamma, \\
   0, & \mu \ge \cot\gamma.
   \end{cases}$$
2. **实际保证捕获集合 $\mathcal{D}_{\text{cap}}(\theta, c, \mu, \pi, m) \subseteq \mathcal{B}(0, r_{\text{adm}})$**：在给定偏航 $\theta$、接触模式 $m$ 与控制器 $\pi$ 下，接触反力与柔顺机制**确实能够沿正确方向将工件导入直壁并稳定落座**的真实偏差吸收集合。**注意**：允许被动偏移 1 mm 并不自动保证在任意接触法向、摩擦与多点接触下都能向正确方向纠正 1 mm，因此 $\mathcal{D}_{\text{cap}}$ 一般为方向相关、模式相关的真子集，其内含保证捕获半径 $r_{\text{cap}} \le r_{\text{adm}}$ 须由接触动力学建模与实验 A1 实测分离确定（不能直接将 $r_{\text{adm}}$ 当作保证捕获半径）。

**真实物理捕获集合（计入偏航与柔顺耦合）**：  
在给定偏航角 $\theta+\phi$ 下，状态 $t$ 经高层指令 $a=(u,\phi)$ 后可被底层柔顺执行器成功捕获的平移集合写作：
$$\mathcal{F}_{\text{comp}}(\theta+\phi; c) := \mathcal{Q}(\theta+\phi; c) \oplus \mathcal{D}_{\text{cap}}(\theta+\phi; c, \mu, \pi).$$
注意：若 $\mathcal{Q}(\theta+\phi; c) = \varnothing$（偏航本身已超出直壁极限），则 $\varnothing \oplus \mathcal{D}_{\text{cap}} = \varnothing$——横向柔顺无法挽救超出直壁极限的纯偏航错位。

### 3.2 定理 2（有限纠偏行程下的条件性临界感知精度界与充分内界）

设传感融合得到的连续状态不确定性集合覆盖为 $\mathcal{T} \times \Theta$（$\Theta = [\hat{\theta} - \epsilon_\theta,\; \hat{\theta} + \epsilon_\theta]$），机器人单步允许的有限纠偏动作域为 $\mathcal{A}_u = \{u \in \mathbb{R}^2 : \|u\|_2 \le s_{\max}\}$、$\mathcal{A}_\phi = \{\phi : |\phi| \le \phi_{\max}\}$。

**关键数学性质（集合求交与 Minkowski 扩张不可交换）**：  
对偏航不确定性区间 $\Theta$，真实物理要求是指令 $u$ 落入“先按各偏航柔顺扩张、再对偏航求交”的集合，它**严格包含**“先求偏航交集、再按共同捕获集扩张”的集合：
$$\mathcal{F}_{\text{comp}}^{\cap}(\Theta, \phi; c) := \bigcap_{\theta \in \Theta}\Big(\mathcal{Q}(\theta+\phi; c) \oplus \mathcal{D}_{\text{cap}}(\theta+\phi)\Big) \;\supseteq\; \mathcal{Q}_\cap(\Theta, \phi; c) \oplus \mathcal{D}_{\text{cap}}^{\cap}(\Theta, \phi),$$
其中 $\mathcal{Q}_\cap(\Theta,\phi;c) := \bigcap_{\theta\in\Theta}\mathcal{Q}(\theta+\phi;c)$ 为偏航鲁棒刚体多面体（最坏截距 $\underline{s}_i(\Theta,\phi;c)$ 在有限解析临界点上零离散误差求得），$\mathcal{D}_{\text{cap}}^{\cap} := \bigcap_{\theta\in\Theta}\mathcal{D}_{\text{cap}}(\theta+\phi)$ 为对整个偏航区间一致有效的保证捕获内集（若存在内含保证球 $\mathcal{B}(0, r_{\text{cap}}) \subseteq \mathcal{D}_{\text{cap}}^{\cap}$，则 $r_{\text{cap}} \ge 0$ 为保守保证捕获半径）。

记固定估计中心 $\hat{t}$ 在有限行程 $s_{\max}$ 下的**可达刚体安全域**：
$$\mathcal{Q}_{\cap}^{\text{reach}}(\hat{t}, \Theta, \phi; c, s_{\max}) := \mathcal{Q}_\cap(\Theta, \phi; c) \;\cap\; \mathcal{B}(\hat{t}, s_{\max}),$$
其 Chebyshev 内切圆半径 $\rho_{\text{in}}^{\text{reach}}(\hat{t}, \Theta, \phi; c, s_{\max})$ 可由一个 **3 变量二阶锥规划（SOCP）** 精确求得（若交集为空则约定为 $-\infty$）。

> **定理 2（Conditional Critical Perception Accuracy Bound Under Limited Stroke）**：  
> 设平移感知误差集合为欧几里得球 $\mathcal{T} = \mathcal{B}(\hat{t}, \epsilon_t)$，偏航不确定性区间为 $\Theta = [\hat{\theta} - \epsilon_\theta, \hat{\theta} + \epsilon_\theta]$，机器人单步横向纠偏上限为 $s_{\max} > 0$，且在 $\Theta$ 上存在经力学验证的一致保证捕获球 $\mathcal{B}(0, r_{\text{cap}}) \subseteq \mathcal{D}_{\text{cap}}^{\cap}(\Theta, \phi)$（$r_{\text{cap}} \ge 0$）。当 $\phi \in \mathcal{A}_\phi$ 使 $\mathcal{Q}_\cap(\Theta, \phi; c) \ne \varnothing$ 时：
>
> 1. **（条件性充分保证界与理想模型充要界）** 若平移感知误差半径满足：
>    $$\epsilon_t \;\le\; \epsilon_t^{\text{suff}}(\hat{t}; c, \epsilon_\theta, s_{\max}, r_{\text{cap}}, \phi) \;:=\; r_{\text{cap}} + \rho_{\text{in}}^{\text{reach}}(\hat{t}, \Theta, \phi; c, s_{\max}),$$
>    则**充分保证**存在满足行程限制 $\|u\|_2 \le s_{\max}$ 的公共平移纠偏指令 $u$，使得 $\mathcal{B}(\hat{t}+u, \epsilon_t) \subseteq \mathcal{F}_{\text{comp}}^{\cap}(\Theta, \phi; c)$（即所有连续位姿均落入柔顺捕获域）。  
>    - **退化特例 1（理想各向同性常捕获球 + 无行程限制）**：当 $\mathcal{D}_{\text{cap}}(\theta) \equiv \mathcal{B}(0, r_{\text{cap}})$ 与偏航无关且 $s_{\max} \to \infty$ 时，由 Rådström–Minkowski 消去定理，上式在集合模型 $\mathcal{Q}_\cap \oplus \mathcal{B}(0, r_{\text{cap}})$ 内退化为**精确充要条件** $\epsilon_t \le r_{\text{cap}} + \rho_{\text{in}}(\mathcal{Q}_\cap)$。  
>    - **退化特例 2（圆形内孔 + 刚体 $r_{\text{cap}}=0$ + 固定行程 $s$）**：可达交集条件直接导出 $|r - s| \le c_{\text{eff}}$ 与余弦方向误差界 $|\delta| \le \arccos\!\left(\frac{r^2+s^2-c_{\text{eff}}^2}{2rs}\right)$。
> 2. **（对偏航的临界感知精度上界）** 若偏航误差 $\epsilon_\theta$ 超过轮廓的**最大偏航容限**
>    $$\epsilon_\theta^*(c) := \sup\left\{ \epsilon_\theta \ge 0 : \exists \phi \in \mathcal{A}_\phi,\; \mathcal{Q}_\cap([-\epsilon_\theta, \epsilon_\theta], \phi; c) \ne \varnothing \right\},$$
>    则在仅依靠横向柔顺捕获的模型下，无论平移测量多精确（即便 $\epsilon_t = 0$），均不存在无碰撞的单步公共纠偏动作。
> 3. **（固定接触模式与偏航下的低维凸优化 SOCP）** 当视觉连续椭球 $\mathcal{E}_V = \{t : \|E_V^{-1}(t - \hat{t}_V)\|_2 \le 1\}$ 与定理 1 给出的全部相容接触模式交集 $\mathcal{X}_{F,m}$ 构造连续不确定性集合 $\mathcal{T}_{VF,m} = \mathcal{E}_V \cap \mathcal{X}_{F,m}$ 时，对所有相容模式 $m \in \mathcal{M}_{\text{cons}}$ **同时取交集**求公共安全动作：
>    $$\max_{\|u\|_2 \le s_{\max},\; g \in \mathbb{R}} \; g \quad \text{s.t.} \quad \forall m \in \mathcal{M}_{\text{cons}},\;\forall i=1,\dots,m_{\text{wall}}:\;\; n_i^\top u + h_{\mathcal{T}_{VF,m}}(n_i) + g \le \underline{s}_i(\Theta_{VF,m}, \phi; c) + r_{\text{cap},m}^{\text{eff}},$$
>    同时要求刚体偏航可行条件 $\rho_{\text{in}}(\Theta_{VF,m}, \phi; c) \ge 0$ 成立。固定 $\phi$ 与有限模式集合 $\mathcal{M}_{\text{cons}}$ 时，该问题为 3 变量标准凸 SOCP（实际在线求解耗时须由实验 A4 实测 P50/P95/P99，不预先承诺低于 1 ms）。

**证明要点（结论 1）**：  
因 $\mathcal{Q}_\cap^{\text{reach}} \subseteq \mathcal{Q}_\cap$ 为非空紧致凸集，且 $\mathcal{B}(\hat{t}+u, \epsilon_t) \subseteq \mathcal{Q}_\cap^{\text{reach}} \oplus \mathcal{B}(0, r_{\text{cap}}) \subseteq \mathcal{Q}_\cap \oplus \mathcal{D}_{\text{cap}}^{\cap} \subseteq \mathcal{F}_{\text{comp}}^{\cap}$：
- 当 $\epsilon_t \ge r_{\text{cap}}$ 时，由 Rådström–Minkowski 消去定理，$\mathcal{B}(\hat{t}+u, \epsilon_t) \subseteq \mathcal{Q}_\cap^{\text{reach}} \oplus \mathcal{B}(0, r_{\text{cap}}) \iff \mathcal{B}(\hat{t}+u, \epsilon_t - r_{\text{cap}}) \subseteq \mathcal{Q}_\cap^{\text{reach}}$，存在 $u$（且圆心 $q^* = \hat{t}+u \in \mathcal{Q}_\cap^{\text{reach}} \subseteq \mathcal{B}(\hat{t}, s_{\max}) \implies \|u\|_2 \le s_{\max}$）当且仅当 $\epsilon_t - r_{\text{cap}} \le \rho_{\text{in}}^{\text{reach}}$。
- 当 $\epsilon_t < r_{\text{cap}}$ 时，任取 $q^* \in \mathcal{Q}_\cap^{\text{reach}}$ 令 $u = q^* - \hat{t}$ 满足 $\|u\|_2 \le s_{\max}$ 且 $\mathcal{B}(q^*, \epsilon_t) \subseteq \mathcal{B}(q^*, r_{\text{cap}}) \subseteq \mathcal{Q}_\cap^{\text{reach}} \oplus \mathcal{B}(0, r_{\text{cap}})$。
因 $\mathcal{Q}_\cap \oplus \mathcal{D}_{\text{cap}}^\cap \subseteq \mathcal{F}_{\text{comp}}^\cap$ 一般为真包含，故对一般偏航相关捕获域，本界为**严格充分条件**。$\square$

### 3.3 推论 1：可事前计算的五类视觉-力觉决策区域（Five-Regime Complementarity）

记 $\mathcal{C}_V, \mathcal{C}_F, \mathcal{C}_{VF}$ 分别为视觉、力觉及联合相容集在定理 2 下的公共可行动作集合（工艺门槛 $d_{\text{safe}}$）。在物理参数空间 $(c,\, \epsilon_{t,V},\, \epsilon_{\theta,V},\, \epsilon_f,\, \epsilon_\tau,\, \mu,\, s_{\max})$ 上，事前可计算以下五类区域边界（核心研究价值在于**从物理参数跨工件提前预测边界并在新工件与实机上验证**，而非五类标签划分本身）：

| 区域 | 视觉 $\mathcal{C}_V$ | 力觉 $\mathcal{C}_F$ | 联合 $\mathcal{C}_{VF}$ | 决策意义与验证重点 |
|---|---|---|---|---|
| **区域 I** | 非空 | 非空 | 非空 | 任一模态均足够（如 $c=3\text{ mm}$ + 清晰新帧） |
| **区域 II** | 非空 | 空 | 非空 | 视觉主导（如大偏移下力觉角误差超界或模式重叠） |
| **区域 III** | 空 | 非空 | 非空 | 力觉主导（如视觉遮挡/小偏移下视觉方向误差极大） |
| **区域 IV（核心）** | **空** | **空** | **非空** | **视觉-力觉必须融合区**：单模态各自均无法保证公共可行动作，但交集 $\mathcal{X}_V \cap \mathcal{X}_F$ 恢复公共安全动作 |
| **区域 V** | 空 | 空 | 空 | 显式区分三种成因：① 感知信息不足；② 动作行程 $s_{\max}$ 不足；③ 真实机械/偏航不可行（禁止直接宣称主动探触必能解决） |

> **注 3.1（单次平壁触探的切向不可观性与相区 IV 有限互补带 — S1-A4 关键理论澄清）**：  
> 在单次垂直平壁探触下，力觉仅能从法向半空间裁剪视觉误差盘 $\mathcal{B}(\hat{t}_V, \epsilon_{t,V})$，无法直接观测沿该壁面切向的平移；若切面距圆盘中心偏移 $d$，剩余弓形域的法向宽度为 $\epsilon_{t,V} - d$，而切向弦长仍为 $2\sqrt{\epsilon_{t,V}^2 - d^2}$（$d>0$ 时）或 $2\epsilon_{t,V}$（$d \le 0$ 时）。由此得出两条与 S1-A4 完全吻合的相图边界律：
> 1. **偏航硬天花板**：一旦视觉偏航不确定性 $\epsilon_{\theta,V} > \epsilon_\theta^*(c)$（例如 G2 `1.2/0.6 mm` 直壁极限仅 `±2.025° / ±1.004°`，而 A4 合成视觉误差为 `±3.0°`），单次平面探触难以压缩偏航至阈值内，必然大面积落入**相区 V**；
> 2. **平移有限互补带**：相区 IV 并非在任意大的 $\epsilon_{t,V}$ 下都存在，而是集中分布在一个**有限带宽的临界互补带**内——当 $\epsilon_{t,V} \le \rho_{\text{in}} + r_{\text{cap}}$ 时属于**相区 II**（视觉单独已足够）；当 $\epsilon_{t,V}$ 超出该带上限且力觉半空间截割后的切向弦长仍大于有效容许宽度时，必然转入**相区 V**（单次触探在几何上不可认证，诚实退出是唯一安全选择）。因此，实验验证必须在真实眼在手相机误差覆盖的二维 $(\epsilon_{t,V}, \epsilon_{\theta,V})$ 平面上绘制完整相图，而非仅测相区 V 内的单点。

### 3.4 新定理 3（相图驱动受控触探的精确凸集雕琢与有限步可认证上界）

S1-A5 已在 5 种工装、7,392 组格点上实证：在纯非圆外槽（G2、G4）上，单次平底垂直触探受制于**多点压心跨腔（面积保留 `96.7%–99.6%`）**与**单壁切向不可观**，严格融合相区 IV 占比不足 `0.01%`。为打破这一物理天花板、且保持 100% 适用于 50 Hz Doosan 实机的纯调平垂直动作原语（无需高风险侧刮或 3D 倾角运动学非线性），本节建立**相图驱动的按需多触点集合雕琢定理（Phase-Guided Multi-Touch Set-Carving）**。

设工装入口带名义宽度为 $w_{\text{ch}} \ge 0$、斜角 $45^\circ$ 的均匀倒角（槽口顶面标称高度 $z_{\text{rim}}$），高度观测与弹性变形综合保守容差为 $\delta_{\text{excl}}, \delta_{\text{incl}} > 0$。令机器人先高位调平（$\psi \approx 0$），每次在已知相对平移偏置 $u_k \in \mathbb{R}^2$ 处沿 $-z_H$ 慢速受控下探，直至触力达 $\tilde{f}_z \ge F_{\text{stop}}$ 或进入直壁段（$z_k < z_{\text{rim}} - w_{\text{ch}} - \delta_0$），测得停止高度 $z_k$ 与力螺旋 $\tilde{w}_k = (\tilde{f}_k, \tilde{\tau}_k)$。记当前连续相容位姿集合为有限凸多边形分片之并 $\mathcal{X}_{k-1} = \bigcup_{\ell} (P_\ell \times \Theta_\ell)$（$\mathcal{X}_0 = \mathcal{X}_V$）。

> **定理 3（Exact Convex Set-Carving & Finite-Step Certifiability of Guarded Vertical Probing）**：  
> 设偏航不确定性满足直壁可行条件 $\epsilon_{\theta,V} < \epsilon_\theta^*(c)$，且第 $k$ 次调平垂直探触在已知偏置 $u_k$ 处产生观测 $(z_k, \tilde{w}_k)$：
>
> 1. **（平顶未入槽的精确凸多边形补集雕琢）** 若工件停留在槽口顶面（$z_k \ge z_{\text{rim}} - \delta_{\text{drop}}$），则真实相对位姿不可能位于缩紧后的倒角入口多边形 $\mathcal{Q}_{\text{excl}}(\theta) := \mathcal{Q}(\theta;\, c + w_{\text{ch}} - \delta_{\text{excl}})$ 内部。因为凸多边形的补集恰为 $m$ 个外半空间的精确有限并：
>    $$\mathbb{R}^2 \setminus \operatorname{int}\!\big(\mathcal{Q}_{\text{excl}}(\theta)\big) \;=\; \bigcup_{j=1}^{m} \left\{ p \in \mathbb{R}^2 : n_j^\top p \ge s_j(\theta;\, c + w_{\text{ch}} - \delta_{\text{excl}}) \right\},$$
>    故更新后的相容集
>    $$\mathcal{X}_k \;=\; \Big(\mathcal{X}_{k-1} \setminus \operatorname{int}\big(-u_k + \mathcal{Q}_{\text{excl}}\big)\Big) \;\cap\; \mathcal{X}_{F,\text{CoP}}^{\text{mp}}(\tilde{w}_k; u_k)$$
>    仍为**精确的有限连续凸分片之并**（零平移网格离散误差、对任意多点平底接触严格保真），且每次未入槽至少从 $\mathcal{X}_{k-1}$ 中挖去一整块半径为 $\rho_{\text{in}}(\mathcal{Q}_{\text{excl}})$ 的核心区域。
> 2. **（倒角/槽口入深的精确多边形交集与摩擦锥壁面约束）** 若工件跌入倒角或槽口（$z_k < z_{\text{rim}} - \delta_{\text{drop}}$，实测入深 $d_k := z_{\text{rim}} - z_k$）：
>    - **直入直壁**：若 $d_k > w_{\text{ch}} + \delta_{\text{incl}}$ 且未过载，工件已物理进入直壁腔内，直接无缝切换至 XY 导纳插装到底；
>    - **停于倒角段**：则真实位姿必同时落在**扩宽后的当前高度入口多边形**内：
>      $$\mathcal{X}_k \;\subseteq\; \mathcal{X}_{k-1} \;\cap\; \Big(-u_k + \mathcal{Q}\big(\theta;\, c + \max(0, w_{\text{ch}} - d_k) + \delta_{\text{incl}}\big)\Big),$$
>      且至少存在一条倒角壁面 $j$ 处于接触带 $n_j^\top(t + u_k) \ge s_j(\theta;\, c + \max(0, w_{\text{ch}} - d_k) - \delta_{\text{incl}})$；当侧向反应力显著（$\|\tilde{f}_{\perp,k}\|_2 > f_{\text{lat,min}}$）且 $45^\circ$ 倒角摩擦满足 $\mu \le \mu_{\max}$ 时，接触壁面法向还须满足库仑摩擦锥方向一致性条件，进一步从周界中剪除背向侧壁。
> 3. **（相图驱动最小步数上界与零冗余选择性）** 采用如下确定性策略：每步先在 $\mathcal{X}_k$ 上运行定理 2 认证求解器，一旦认证成功即刻停止探触并执行公共安全动作；若仍处相区 V，则选取当前最大面积剩余凸分片 $P_{\ell^*}$ 的 Chebyshev 中心 $c_{\ell^*}$ 令 $u_{k+1} = -c_{\ell^*}$ 进行下一次探触。则：
>    - **相区 II 零代价**：当 $\mathcal{X}_0 = \mathcal{X}_V$ 落入相区 II 时，所需探触次数严格为 **$K = 0$**；
>    - **相区 V 有限步必入槽上界**：记 $\mathcal{Q}_{\text{excl}}$ 覆盖初始平移不确定盘 $\mathcal{B}(0, \epsilon_{t,V})$ 的最小平移覆盖数为 $N_{\text{cov}}(\epsilon_{t,V}, \mathcal{Q}_{\text{excl}})$。由于每次未入槽均精确挖除中心在 $-u_k$、形状为 $\mathcal{Q}_{\text{excl}}$ 的开集（面积不小于 $|\mathcal{Q}_{\text{excl}}|$ 或与剩余集交出显著面积），至多经过有限步 $K \le N_{\text{cov}}$ 次探触必然落入倒角/槽口触发第 2 条的强收缩，恢复公共安全动作（多触点认证相区 IV）。

**证明要点**：结论 1 直接由凸多边形交集德摩根律 $\mathbb{R}^2 \setminus \bigcap_j H_j^- = \bigcup_j H_j^+$ 及定理 1b 保真性得出。结论 2 由 $45^\circ$ 倒角在深度 $d_k$ 处的有效横截面扩张恰好为 $\max(0, w_{\text{ch}} - d_k)$ 及上下高度容差 $\delta_{\text{incl}}$ 得出。结论 3 由每次未入槽严格剔除包含 $-u_k$ 的开邻域 $-u_k + \operatorname{int}(\mathcal{Q}_{\text{excl}})$，任意有限次未入槽探触点两两之间均不可能互落入对方的 $\mathcal{Q}_{\text{excl}}$ 内部（构成 $\mathcal{B}(0, \epsilon_{t,V})$ 内的填充点集），故其总数严格受限于相应的填充/覆盖数上界。$\square$

### 3.5 命题 3（实证边界与无调参相图驱动三层执行架构 `PG-3T`）

S1-A6 在 256 组非圆紧公差闭环上验证了上述凸集雕琢的真实力学边界：在 `C0` 相区 II 实现了 `64/64` 零探触完美认证；但在困难工况（`H1`、`H2`）下，刚性位置伺服在 $45^\circ$ 倒角受载时仍存在 `0.38–0.51 mm` 弹性横移（超出静态刚体假设），且在小倒角（`0.5 mm`）下缩紧排除带仅剩 `0.50 mm`，使得**纯最坏情况硬集合雕琢在相区 V 中过于保守**（反而落后于单触定理 1 加权与覆盖数多触倒角接管）。

据此，直接从 CAD 几何与定理 2 导出**无事后拟合超参数的相图驱动三层在线执行架构（Phase-Guided Three-Tier Executive, `PG-3T`）**。定义单次居中调平下落命中倒角漏斗 $\mathcal{Q}(\theta; c + w_{\text{ch}})$ 的**精确几何先验命中概率**：
$$p_{\text{hit}}^{\text{exact}}(\mathcal{P}, c, w_{\text{ch}}, \epsilon_{t,V}, \epsilon_{\theta,V}) \;:=\; \frac{1}{2\epsilon_{\theta,V}}\int_{-\epsilon_{\theta,V}}^{\epsilon_{\theta,V}} \frac{\mathrm{Area}\!\Big(\mathcal{Q}(\theta;\, c + w_{\text{ch}}) \cap \mathcal{B}(0, \epsilon_{t,V})\Big)}{\pi \epsilon_{t,V}^2}\, d\theta \;\in\; [0, 1].$$
在线仅依据可观测量 $(\text{CAD}, w_{\text{ch}}, \epsilon_{t,V}, \epsilon_{\theta,V})$ 自动分流为三层：
1. **Tier 1（相区 II 认证直放：$\mathcal{C}_V(c, r_{\text{cap}}) \ne \varnothing$）**：**0 次探触**，直接执行定理 2 认证安全动作 + 高位调平 + `0.25 N` 死区 XY 导纳（最短节拍、零风险）；
2. **Tier 2（漏斗主导区：$\mathcal{C}_V = \varnothing$ 且 $p_{\text{hit}}^{\text{exact}} \ge 0.50$）**：单次视觉/融合大概率落入倒角可捕获带，执行 **1 次受控探触 + 定理 1 误差半径 $\rho_m(\tilde{w})$ 反比加权融合（`M4`）+ 死区 XY 导纳**（兼顾高物理落座率、高严格居中余量 `S` 与短节拍）；
3. **Tier 3（超漏斗精密区：$\mathcal{C}_V = \varnothing$ 且 $p_{\text{hit}}^{\text{exact}} < 0.50$）**：单次直落超半数概率直接撞击平顶，启动**覆盖数引导的多点慢速垂直轻触（$K_{\max}=4$：中心 + $0.6\epsilon_{t,V}$ 正三角覆盖点）+ 触及倒角/直壁原地无缝导纳接管**（大幅压低碰撞过载率）。

该分流规则不含任何针对特定测试集拟合的经验常数（唯一分界线为 $p_{\text{hit}}^{\text{exact}} = 0.50$ 的自然几何对称点），可直接零样本推广至任意未见凸多边形轮廓、间隙与倒角宽度。

---

## 4. 【条件启用扩展模块 · 暂缓】50 Hz 离散延迟导纳的无源性、能量罐与力锥安全滤波

> **状态声明**：本节为**备选控制理论扩展（当前主论文暂不启用）**。本节推导建立在线性弹性环境、固定步数延迟 $d$ 等简化假设下，尚不足以单独保证一般六自由度非线性接触不发生弹跳或卡滞。**仅当第 1 周 Doosan 实机摸底（B2/B6）确证普通调平+固定导纳在 50 Hz 下存在显著延迟失稳时，才激活本节扩展。**

针对 Doosan M0609 真实硬件约束——**控制周期 $T_s = 20\text{ ms}$（50 Hz TCP `servol`）、环路延迟 $d \in \{1,2,3\}$ 步（20–60 ms）、眼在手上 D435i 异步低频更新（15–30 Hz）**——构建底层 6-DOF 安全柔顺控制器。

### 4.1 离散半隐式导纳动力学与异步参考切换

记 6-DOF 广义位姿误差 $e_k = x_k \boxminus x_{r,k} \in \mathbb{R}^6$（平移作差、姿态用 $SO(3)$ 李代数对数映射 $\operatorname{Log}(R_{r,k}^\top R_k)^\vee$，杜绝欧拉角奇异与相减错误），广义速度 $v_k \in \mathbb{R}^6$，外力螺旋 $w_{\text{ext},k} \in \mathbb{R}^6$。采用能量耗散特性最优的**半隐式（后向欧拉）离散导纳律**：
$$M_d \frac{v_{k+1} - v_k}{T_s} + D_{d,k} v_{k+1} + K_d e_{k+1} = w_{\text{ext},k}, \qquad x_{k+1} = x_k \boxplus (T_s v_{k+1}),$$
其中 $M_d, D_{d,k}, K_d \succ 0$ 为对称正定对角/块对角矩阵。

当上层 SOCP 或异步视觉在第 $k$ 步给出新目标位姿 $x_r^*$ 时，**不直接阶跃替换 $x_{r,k}$**，而是通过标量调制系数 $\beta_k \in [0, 1]$ 平滑推进参考位姿：
$$x_{r,k+1} = x_{r,k} \boxplus \big(\beta_k (x_r^* \boxminus x_{r,k})\big) =: x_{r,k} \boxplus \delta x_{r,k}.$$

### 4.2 定理 3（离散延迟无源性准则与零冲击能量罐调制）

定义系统机械储能 $V_k := \frac{1}{2} v_k^\top M_d v_k + \frac{1}{2} e_k^\top K_d e_k$，并引入受限虚拟能量罐 $E_k \in [E_{\min}, E_{\max}]$（$E_{\min} > 0$）：
$$E_{k+1} = \operatorname{sat}_{[E_{\min}, E_{\max}]}\!\Big(E_k + \gamma_{\text{diss}} T_s v_{k+1}^\top D_{d,k} v_{k+1} - P_{\text{ref},k}(\beta_k)\Big), \qquad \gamma_{\text{diss}} \in (0, 1),$$
其中异步参考更新注入的虚拟势能增量为：
$$P_{\text{ref},k}(\beta_k) := \frac{1}{2}(e_{k+1} - \delta x_{r,k})^\top K_d (e_{k+1} - \delta x_{r,k}) - \frac{1}{2} e_{k+1}^\top K_d e_{k+1} = -e_{k+1}^\top K_d \delta x_{r,k} + \frac{1}{2}\delta x_{r,k}^\top K_d \delta x_{r,k}.$$

> **定理 3（Discrete-Time Delayed Passivity & Zero-Spike Asynchronous Reference Switching）**：  
> 考虑上述采样周期为 $T_s$、具有 $d \in \mathbb{N}$ 步测量与通信总延迟的 6-DOF 离散导纳闭环与刚度上界为 $K_e \succeq 0$ 的被动刚性环境交互。若满足以下两个条件：
>
> 1. **（离散延迟无源阻尼条件）** 接触阶段在线阻尼矩阵满足：
>    $$(1 - \gamma_{\text{diss}}) D_{d,k} + \frac{T_s}{2} K_d \;\succeq\; \left(d + \frac{1}{2}\right) T_s K_e + \sigma I, \qquad \sigma > 0;$$
> 2. **（能量罐参考调制条件）** 异步视觉/SOCP 目标切换步长系数 $\beta_k \in [0, 1]$ 在每周期按闭式二次不等式选取为满足下式的最大值：
>    $$P_{\text{ref},k}(\beta_k) \;\le\; \min\!\big(E_k - E_{\min},\; P_{\max}\big),$$
>
> 则总储能函数 $W_k := V_k + E_k + V_{\text{env},k} + V_{\text{delay},k}$ 沿闭环轨迹**严格单调非增**（无外激励时 $\Delta W_k \le -\sigma T_s \|v_{k+1}\|_2^2 \le 0$），闭环系统在**任意异步视觉更新时刻与任意有界参考跳变下**保持**离散输入-输出无源性与 $L_2$ 稳定性**，不会发生接触弹跳或发散振荡。

**证明要点（核心代数恒等式已精确验算）**：  
对任意对称正定阵 $A$，恒有 $\frac{1}{2}a^\top A a - \frac{1}{2}b^\top A b = a^\top A(a-b) - \frac{1}{2}(a-b)^\top A(a-b)$。据此计算固定参考 $x_{r,k}$ 下的单步机械能差分 $V_{k+1}^- - V_k$：
$$\begin{aligned}
V_{k+1}^- - V_k
&= v_{k+1}^\top M_d(v_{k+1}-v_k) - \frac{1}{2}\|v_{k+1}-v_k\|_{M_d}^2 + T_s v_{k+1}^\top K_d e_{k+1} - \frac{1}{2}T_s^2 \|v_{k+1}\|_{K_d}^2 \\
&= T_s v_{k+1}^\top w_{\text{ext},k} - T_s v_{k+1}^\top \Big(D_{d,k} + \frac{T_s}{2} K_d\Big) v_{k+1} - \frac{1}{2}\|v_{k+1}-v_k\|_{M_d}^2.
\end{aligned}$$
对于被动弹性环境 $w_{\text{true},k+1} = -K_e (x_{k+1} - x_{\text{env}})$，环境势能差分满足 $V_{\text{env},k+1} - V_{\text{env},k} = -T_s v_{k+1}^\top w_{\text{true},k+1} - \frac{1}{2}T_s^2 \|v_{k+1}\|_{K_e}^2$。因存在 $d$ 步环路延迟，实际接入导纳的力与当前力之差为 $w_{\text{ext},k} - w_{\text{true},k+1} = K_e (x_{k+1} - x_{k-d}) = T_s K_e \sum_{j=0}^{d} v_{k+1-j}$。故延迟做功项为：
$$T_s v_{k+1}^\top (w_{\text{ext},k} - w_{\text{true},k+1}) = T_s^2 v_{k+1}^\top K_e v_{k+1} + T_s^2 \sum_{j=1}^{d} v_{k+1}^\top K_e v_{k+1-j}.$$
对每个交叉项应用 Young 不等式 $v_{k+1}^\top K_e v_{k+1-j} \le \frac{1}{2}\|v_{k+1}\|_{K_e}^2 + \frac{1}{2}\|v_{k+1-j}\|_{K_e}^2$，并引入离散延迟蓄能项
$$V_{\text{delay},k} := \frac{1}{2} T_s^2 \sum_{j=1}^{d} (d + 1 - j) \|v_{k+1-j}\|_{K_e}^2 \ge 0,$$
联立可得 $V_{\text{delay},k+1} - V_{\text{delay},k} = \frac{d}{2}T_s^2\|v_{k+1}\|_{K_e}^2 - \frac{1}{2}T_s^2\sum_{j=1}^d \|v_{k+1-j}\|_{K_e}^2$。将所有项相加，延迟交叉项完全消去，且环境项 $-\frac{1}{2}T_s^2\|v_{k+1}\|_{K_e}^2$ 抵消一半 $j=0$ 项，最终精确得到：
$$W_{k+1} - W_k \le -T_s v_{k+1}^\top \left[(1-\gamma_{\text{diss}})D_{d,k} + \frac{T_s}{2} K_d - \left(d+\frac{1}{2}\right)T_s K_e\right] v_{k+1} - \frac{1}{2}\|v_{k+1}-v_k\|_{M_d}^2 \le -\sigma T_s \|v_{k+1}\|_2^2 \le 0.$$
同时因 $P_{\text{ref},k}(\beta_k) \le E_k - E_{\min}$，能量罐恒满足 $E_{k+1} \ge E_{\min} > 0$，闭环总能量严格有界且耗散。$\square$

> **立刻发现原有 Doosan 实机代码的隐患**：  
> 代入 Doosan M0609 参数（$T_s = 0.02\text{ s}$，实测延迟 $d \approx 2$，金属/硬塑料接触等效刚度 $K_e \approx 3000\text{–}5000\text{ N/m}$），定理 3 指出接触瞬间至少需要等效阻尼 $D_d > (2 + 0.5)\times 0.02 \times 3000 = 150\text{ N}\cdot\text{s/m}$（硬接触需 $250\text{ N}\cdot\text{s/m}$ 以上）；而旧 C++ 原型代码（`ft_admittance_xyz`）的固定阻尼仅为 **$12\text{ N}\cdot\text{s/m}$**——这正是低频 TCP 伺服一碰硬工件就剧烈弹跳甚至触发保护停机的根源！通过本定理的**接触自适应变阻尼**（空场小阻尼快跟、触壁瞬间按定理 3 切入无源阻尼下界 + 能量罐限幅），既不牺牲节拍又从理论上根治硬接触失稳。

### 4.3 离散力-力矩锥安全屏障过滤器（Discrete Wrench-Cone CBF-QP）

在定理 3 的名义无源速度 $v_{\text{nom},k+1}$ 之后，叠加一个 **6 变量极速 QP 安全滤波器**（求解时间 $< 0.2\text{ ms}$），同时约束三类物理安全屏障：
1. **合力上限屏障**：$h_1(w) = F_{\max}^2 - \|f\|_2^2 \ge 0$；
2. **合力矩上限屏障**：$h_2(w) = \tau_{\max}^2 - \|\tau\|_2^2 \ge 0$；
3. **防卡滞/防楔紧力锥屏障**（区别于普通只限力的 CBF！）：在直壁推进段（$z < z_{\text{mouth}}$），约束侧向力与轴向推力比及弯矩比，防止进入楔紧区：
   $$h_3(w) = \eta_{\text{jam}} |f_z| - \|f_\perp\|_2 + \varepsilon_{\text{jam}} \ge 0.$$

利用局部等效接触刚度估计 $\widehat{K}_e$（$w_{k+1} \approx w_k - T_s \widehat{K}_e v_{k+1}$），离散 CBF 约束化为对 $v_{k+1}$ 的线性不等式：
$$\min_{v_{k+1}} \; \|v_{k+1} - v_{\text{nom},k+1}\|_{W_v}^2 \quad \text{s.t.} \quad \nabla h_r(w_k)^\top (-T_s \widehat{K}_e v_{k+1}) \ge -\alpha_r h_r(w_k),\; r\in\{1,2,3\},$$
并叠加 Doosan `servol()` 的物理速度与加速度盒约束（$\|v\|_\infty \le v_{\max},\; \|v_{k+1}-v_k\|_\infty \le T_s a_{\max}$）。

---

## 5. 论文核心章节与实验验证一一映射表（Paper-Driven）

| 论文核心论点 | 对应数学定理 | 仿真验证（`Gemini/sprint1`） | Doosan M0609 实机验证 |
|---|---|---|---|
| 多接触模式力矩反演上界、非圆几何偏角与多点压心凸包反投影 | **引理 1 + 定理 1 & 1b** | A3（217/217 单点覆盖、36.5° 几何偏角、最小预载定律）+ A4/A5（37/37 非圆多点误排与 21/21 空集全部消除，同时揭示平触 `96.7–99.6%` 面积保留上限） | XJC 标定 $(\epsilon_f,\epsilon_\tau)$ 与预载均值噪声，验证实机反演覆盖率 |
| 有限行程柔顺捕获域与二维 $(\epsilon_{t,V}, \epsilon_{\theta,V})$ 五相区边界预测 | **定理 2 + 推论 1 + 注 3.1** | A1（捕获机理分离）+ A2（纯 D/切角矩形解耦）+ A5（5 工装二维相图精确吻合解析边界，证明单次平触非圆相区 IV < 0.01%） | 按实机 B1–B3 实测 $(\epsilon_{t,V},\epsilon_{\theta,V})$ 标定所处相区，在 3D 打印可调垫片工装上跨间隙验证 |
| 相图驱动三层在线执行架构 `PG-3T` 与硬集合雕琢边界 | **定理 3 + 命题 3** | A6（证实 C0 零探触 64/64 及硬集合雕琢的受载横移/小倒角边界）+ **S1-Final（统一 `PG-3T` 在 A6 256 例汇总 + 全新未见非对称五边形 `G5` 与 `0.8 mm/1.0 mm` 中间参数留出盲测）** | 实机在 Tier 1（0 探触）、Tier 2（1 触 `M4`）与 Tier 3（覆盖数轻触+倒角接管）上验证跨间隙表现 |
| （条件启用）50 Hz 延迟无源性与安全滤波 | **第 4 节（备选）** | 仅当 B2/B6 实测存在真实 50 Hz 接触失稳时启用 | 对比固定导纳 vs 延迟无源阻尼的接触力峰与稳定性 |
