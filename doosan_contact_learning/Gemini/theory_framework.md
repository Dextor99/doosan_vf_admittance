# Track A：核心数学理论框架（可直接用于论文 Section III–IV）

> **目标期刊**：IEEE T-ASE / IEEE T-MECH / RCIM（中科院一区）  
> **建议英文题目**：*Compliance-Aware Perception–Action Feasibility and Mode-Consistent Vision–Force Control for Tight-Clearance Non-Circular Assembly*  
> **建议中文题目**：面向紧公差非圆件装配的柔顺感知-动作可行性理论与接触模式一致视觉-力觉控制

---

## 0. 理论架构总览（三大定理与前人工作的本质区别）

本框架用三个严密衔接的定理，打通以往文献中被割裂的三个层面——**接触力学感知（Sensing）**、**柔顺几何可行性（Geometry & Compliance）**、**低频离散闭环控制（Control）**：

```mermaid
flowchart LR
  T1["定理 1：接触力学力矩反演与多模式可辨识条件<br/>(摩擦锥 + 接触高度 + 6D 传感噪声界)"] --> T2["定理 2：柔顺捕获可行域与连续感知精度相图<br/>(Minkowski 消去律 + 3变量 SOCP + 4相区)"]
  T2 -->|"相区 III：存在安全公共动作"| QP["毫秒级连续 SOCP/QP<br/>生成最优柔顺纠偏目标"]
  T2 -->|"相区 IV：模式歧义/倾角超界"| PROBE["单步确定性消歧动作<br/>(调平 + 最小代价探触)"]
  QP --> T3["定理 3：50 Hz 离散延迟无源性与力锥安全滤波<br/>(能量罐 + 异步视觉无冲击插值 + 防卡滞 CBF)"]
  PROBE --> T3
```

| 现有痛点（V7.0 / 文献局限） | 本理论框架的本质突破 |
|---|---|
| V7.0 采用 2D 刚体零渗透 + 16 点离散假设，一加 ±0.5° 倾角或连续误差即崩盘（`height` 8/48） | 引入 **3D 微倾角扫描损失引理** + **Minkowski 消去律柔顺捕获域** + **连续 SOCP**，既不忽略 3D 倾角，也不对柔顺导纳过度保守 |
| V7.0/ChatGPT 的离散角度容差 $b^*$ 仅是鲁棒可行半径的离散换皮 | 从库仑摩擦锥与 6D 传感噪声 $(\epsilon_f,\epsilon_\tau)$ **解析导出**连续误差半径 $\rho_m(\tilde{w})$ 与闭式临界精度界 $\epsilon_t^*(c,\epsilon_\theta,\mu)$ |
| 简单首触力矩方向法在“槽口接触 vs 柱端接触”时出现**反向纠偏过载** | 定理 1 给出**多接触模式可分离的精确解析条件**，在线识别并规避反向歧义 |
| VFAL / LML / 传统导纳在工业 50 Hz 通信延迟与异步视觉跳变下缺乏硬稳定性与防卡滞保证 | 定理 3 给出 **50 Hz 延迟无源阻尼下界** + **异步参考无能量冲击调制** + **力-力矩锥安全滤波** |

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

> **引理 1（3D Tilt Clearance Loss）**：设工件进入直壁段的有效轴向啮合高度跨度为 $L_{\text{eng}} > 0$，相对槽轴存在小倾角 $\psi = [\alpha, \beta]^\top$（$\|\psi\|_2 \le \epsilon_\psi \ll 1$）。记二维旋转矩阵 $S = \begin{bmatrix}0 & 1 \\ -1 & 0\end{bmatrix}$。则在轴向跨度 $L_{\text{eng}}$ 内，工件横截面沿第 $i$ 条壁面法向 $n_i$ 的 3D 投影外扩量满足精确一阶上界：
> $$\Delta_{\text{tilt},i}(\psi, L_{\text{eng}}) = \frac{L_{\text{eng}}}{2} \big| n_i^\top S \psi \big| + \mathcal{O}\big(R_{\max}\epsilon_\psi^2\big) \;\le\; \frac{L_{\text{eng}}}{2}\epsilon_\psi + \frac{R_{\max}}{2}\epsilon_\psi^2 =: \Delta_{\text{tilt}}(\epsilon_\psi, L_{\text{eng}}),$$
> 其中 $R_{\max} = \max_{p\in\mathcal{P}}\|p\|_2$ 为截面最大半径。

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

### 2.2 定理 1（非渐近精确反演误差界与多模式可分离条件）

> **定理 1（Exact Multi-Mode Contact Wrench Identifiability）**：  
> 设真实接触发生在模式 $m$、真实接触点为 $r_c = [r_\perp^\top, r_z]^\top$（$r_\perp \in \mathcal{R}_m,\; |r_z - \hat{z}_m| \le \delta z_m$），且垂直力读数满足 $\tilde{f}_z > \epsilon_f$。定义模式 $m$ 下的**接触点反演不确定性半径**：
> $$\rho_m(\tilde{w}) := \frac{\epsilon_\tau + \big(|\hat{z}_m| + R_{\max,m}\big)\epsilon_f + \delta z_m \big(\|\tilde{f}_\perp\|_2 + \epsilon_f\big)}{\tilde{f}_z},$$
> 其中 $R_{\max,m} = \sup_{r \in \mathcal{R}_m}\|r\|_2$。则下列三个结论严格成立：
>
> 1. **（精确覆盖界）** 无需任何线性化近似，真实平面接触点必落在观测球内：
>    $$\big\|\hat{r}_\perp^{(m)}(\tilde{w}) - r_\perp\big\|_2 \le \rho_m(\tilde{w}).$$
> 2. **（解析方位角误差界）** 若 $R_{\min,m} := \inf_{r\in\mathcal{R}_m}\|r\|_2 > \rho_m(\tilde{w})$，则力矩反演纠偏方位角 $\hat{\varphi}_m = \operatorname{atan2}(\hat{r}_y^{(m)}, \hat{r}_x^{(m)})$ 的最大方向角误差严格有界：
>    $$|\Delta \varphi_m| \le \alpha_m(\tilde{w}) := \arcsin\!\left(\frac{\rho_m(\tilde{w})}{R_{\min,m}}\right).$$
> 3. **（双模式严格可分离条件）** 给定两种接触模式 $m_1, m_2 \in \mathcal{M}$（如内柱接触 vs 外槽接触），记二者高度差引起的摩擦-力臂平移向量为 $s_{12}(\tilde{w}) := (\hat{z}_{m_1} - \hat{z}_{m_2})\frac{\tilde{f}_\perp}{\tilde{f}_z}$。若观测满足：
>    $$\operatorname{dist}\!\Big(\mathcal{R}_{m_1},\; \mathcal{R}_{m_2} + s_{12}(\tilde{w})\Big) > \rho_{m_1}(\tilde{w}) + \rho_{m_2}(\tilde{w}),$$
>    则模式 $m_1$ 与 $m_2$ **可由单帧 6D 力螺旋严格区分**（至多一个模式满足相容条件 $\operatorname{dist}(\hat{r}_\perp^{(m)}, \mathcal{R}_m) \le \rho_m(\tilde{w})$）。反之，若两模式均相容，则仅凭当前力螺旋存在**物理不可消除的模式歧义**，禁止直接执行单一方向启发式纠偏。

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
- **量化最小探触载荷**：在 Doosan XJC 静态残差 $\epsilon_f \approx 0.15\text{ N}$、$\epsilon_\tau \approx 0.01\text{ N}\cdot\text{m}$、力臂 $R \approx 25\text{ mm}$ 下，若想让方向误差角 $\alpha_m \le 15^\circ$（即 $\rho_m \le 6.5\text{ mm}$），由定理 1 直接反推出**首触法向力至少需达到 $\tilde{f}_z \ge 2.5\text{–}3.5\text{ N}$**——彻底解释了为何 `p0` 里 $0.015\text{ N}$ 的微接触在真机上完全不可用！
- **根治反向纠偏**：由结论 3 可在线判定“柱端接触”与“槽口接触”是否重叠；一旦两者均相容，进入相区 IV 触发单步消歧，不再盲推过载。

---

## 3. 定理 2：柔顺捕获可行域、临界感知精度与视觉-力觉互补相图

### 3.1 构型空间与柔顺捕获映射（解决 V7 刚体过保守缺陷）

固定偏航角 $\theta$、单边间隙 $c$ 与微倾角界 $\epsilon_\psi$，定义计入 3D 倾角损失后的**直壁安全构型多面体**：
$$\mathcal{Q}(\theta; c) := \left\{ q \in \mathbb{R}^2 : n_i^\top q \le s_i(\theta; c),\quad i=1,\dots,m \right\},$$
其中有效截距为：
$$s_i(\theta; c) := b_i + c - h_{\mathcal{P}}(R_\theta^\top n_i) - \Delta_{\text{tilt},i}(\epsilon_\psi, L_{\text{eng}}), \qquad h_{\mathcal{P}}(v) := \max_{p\in\mathcal{P}} v^\top p.$$

> **注 1.1（内孔-中心柱联合约束）**：若工件同时具有中心圆孔（半径 $r_{\text{bore}}$）与中心柱（半径 $r_{\text{post}}$，径向间隙 $c_{\text{in}} = r_{\text{bore}} - r_{\text{post}}$），只需向 $\mathcal{Q}(\theta; c)$ 中追加欧几里得球约束 $\|q\|_2 \le c_{\text{in}} - \Delta_{\text{tilt}}(\epsilon_\psi, L_{\text{post}})$（凸集合，SOCP 直接支持，无需 48 边形近似！）。

**引入底层导纳的物理柔顺捕获半径 $r_{\text{adm}}$**：  
设槽口倒角宽度为 $w_{\text{ch}}$、倒角半角为 $\gamma$（满足无自锁滑动条件 $\mu < \cot\gamma$），底层横向导纳刚度为 $k_\perp$、允许安全侧向力上限为 $F_{\perp,\max}$。在防楔紧条件下，底层导纳可在接触滑动中**被动吸收**的刚体平移顺应量上界为：
$$r_{\text{adm}}(\mu, k_\perp) = \begin{cases}
\min\!\left(w_{\text{ch}},\; \dfrac{F_{\perp,\max}}{k_\perp}\cdot \dfrac{1 - \mu\tan\gamma}{1 + \mu\cot\gamma}\right), & \mu < \cot\gamma, \\
0, & \mu \ge \cot\gamma.
\end{cases}$$

**核心物理事实（量词顺序与 Minkowski 和）**：  
高层先下发一次纠偏指令 $a = (u, \phi)$，随后真实隐藏状态 $(t, \theta) \in \mathcal{U}$ 接触倒角，底层导纳针对**该真实状态**产生一个被动平移顺应 $\delta u \in \mathcal{B}(0, r_{\text{adm}})$。因此，状态 $(t,\theta)$ 在指令 $a=(u,\phi)$ 下能通过柔顺漏斗顺利入槽，**当且仅当**：
$$t + u \in \mathcal{Q}(\theta + \phi; c) \oplus \mathcal{B}(0, r_{\text{adm}}).$$
注意：若 $\mathcal{Q}(\theta+\phi; c) = \varnothing$（偏航本身已超出直壁极限），则 $\varnothing \oplus \mathcal{B}(0, r_{\text{adm}}) = \varnothing$——**横向导纳永远无法挽救超出极限的偏航角**，这与真实三维装配物理完全一致！

### 3.2 定理 2（柔顺捕获临界感知精度界与连续 SOCP 求解）

设经传感融合得到的连续状态不确定性集合可由凸平移集合 $\mathcal{T} \subset \mathbb{R}^2$ 与偏航区间 $\Theta = [\hat{\theta} - \epsilon_\theta,\; \hat{\theta} + \epsilon_\theta]$ 联合覆盖（一般相关集合可通过支撑函数直接推广；此处先给最核心的球/椭球闭式主定理）。

定义固定指令偏航 $\phi$ 下的**偏航鲁棒构型交集**：
$$\mathcal{Q}_{\cap}(\Theta, \phi; c) := \bigcap_{\theta \in \Theta} \mathcal{Q}(\theta + \phi; c) = \left\{ q \in \mathbb{R}^2 : n_i^\top q \le \underline{s}_i(\Theta, \phi; c),\; i=1,\dots,m \right\},$$
其中最坏有效截距 $\underline{s}_i(\Theta, \phi; c) := \min_{\theta \in \Theta} s_i(\theta + \phi; c)$ 可在**有限个解析临界点**（区间端点与对齐角 $\beta_i - \phi - \alpha_l$）上**零离散误差精确求得**。

定义该多面体的 **Chebyshev 内切圆半径**（只需解一个 3 变量线性规划）：
$$\rho_{\text{in}}(\Theta, \phi; c) := \max_{q \in \mathbb{R}^2,\; r \ge 0} r \quad \text{s.t.} \quad n_i^\top q + r \le \underline{s}_i(\Theta, \phi; c),\;\forall i=1,\dots,m.$$
（若 $\mathcal{Q}_\cap = \varnothing$，约定 $\rho_{\text{in}} = -\infty$。）

> **定理 2（Exact Critical Perception Accuracy Bound via Minkowski Cancellation）**：  
> 设平移定位误差集合为欧几里得球 $\mathcal{T} = \mathcal{B}(\hat{t}, \epsilon_t)$，偏航不确定性区间为 $\Theta = [\hat{\theta} - \epsilon_\theta, \hat{\theta} + \epsilon_\theta]$，且底层柔顺捕获半径为 $r_{\text{adm}} \ge 0$。当给定纠偏转角 $\phi$ 满足偏航可行性条件 $\mathcal{Q}_\cap(\Theta, \phi; c) \ne \varnothing$ 时：
>
> 1. **（精确充要条件——Minkowski 消去律）** 存在公共平移纠偏指令 $u \in \mathbb{R}^2$ 使集合 $\mathcal{T} \times \Theta$ 内**所有连续位姿**均被柔顺漏斗捕获（即 $\mathcal{B}(\hat{t}+u, \epsilon_t) \subseteq \mathcal{Q}_\cap(\Theta, \phi; c) \oplus \mathcal{B}(0, r_{\text{adm}})$），**当且仅当**平移感知误差半径满足：
>    $$\epsilon_t \;\le\; \epsilon_t^*(c, \epsilon_\theta, \mu; \phi) \;:=\; r_{\text{adm}}(\mu, k_\perp) + \rho_{\text{in}}(\Theta, \phi; c).$$
> 2. **（对偏航的临界感知精度上界）** 若偏航误差 $\epsilon_\theta$ 超过轮廓的**最大偏航容限**
>    $$\epsilon_\theta^*(c) := \sup\left\{ \epsilon_\theta \ge 0 : \exists \phi \in \mathcal{A}_\phi,\; \mathcal{Q}_\cap([-\epsilon_\theta, \epsilon_\theta], \phi; c) \ne \varnothing \right\},$$
>    则**无论平移测量多精确（即便 $\epsilon_t = 0$）、横向导纳多柔顺**，均不存在无碰撞的单步公共纠偏动作。
> 3. **（任意非球形连续不确定性集合 $\mathcal{U}$ 的毫秒级 SOCP 求解）** 当视觉椭球 $\mathcal{E}_V = \{t : \|E_V^{-1}(t - \hat{t}_V)\|_2 \le 1\}$ 与定理 1 给出的力觉多模式相容集 $\mathcal{U}_{F,m}$ 求交得到一般凸集 $\mathcal{T}_{VF} = \mathcal{E}_V \cap \mathcal{U}_{F,m}$ 时，最大公共柔顺裕度及最优安全纠偏目标由以下**连续二阶锥规划（SOCP）**给出（固定 $\phi$ 下为严格凸优化，变量数仅 3–5 维，无需网格搜索）：
>    $$\max_{u \in \mathcal{A}_u,\; g \in \mathbb{R}} \; g \quad \text{s.t.} \quad \begin{cases}
>    n_i^\top u + h_{\mathcal{T}_{VF}}(n_i) + g \le \underline{s}_i(\Theta_{VF}, \phi; c) + r_{\text{adm}}^{\text{eff}}(\Theta_{VF},\phi), & \forall i=1,\dots,m,\\
>    \rho_{\text{in}}(\Theta_{VF}, \phi; c) \ge g_{\min} \ge 0,
>    \end{cases}$$
>    其中 $r_{\text{adm}}^{\text{eff}} = \min\big(r_{\text{adm}},\, \sup\{r : \mathcal{Q}_\cap(\Theta_{VF},\phi;c) \ne \varnothing\}\big)$ 保证仅在偏航严格可行时激活柔顺扩展，且当内孔-中心柱存在时同步加入二次锥约束 $\|u + t\|_2 \le c_{\text{in}} + r_{\text{adm}} - g$。

**证明要点（结论 1，核心亮点）**：  
$\mathcal{Q}_\cap(\Theta, \phi; c)$ 为非空紧致凸集。分两种情况：
- **情况 A（$\epsilon_t \ge r_{\text{adm}}$）**：将左端拆分为 Minkowski 和 $\mathcal{B}(\hat{t}+u, \epsilon_t) = \mathcal{B}(\hat{t}+u, \epsilon_t - r_{\text{adm}}) \oplus \mathcal{B}(0, r_{\text{adm}})$。由凸分析经典的 **Rådström–Minkowski 消去定理**（对任意闭凸集 $A, C$ 及紧凸集 $B$，$A \oplus B \subseteq C \oplus B \iff A \subseteq C$），包含关系 $\mathcal{B}(\hat{t}+u, \epsilon_t) \subseteq \mathcal{Q}_\cap \oplus \mathcal{B}(0, r_{\text{adm}})$ 严格等价于 $\mathcal{B}(\hat{t}+u, \epsilon_t - r_{\text{adm}}) \subseteq \mathcal{Q}_\cap$，而后者存在解 $u$ 当且仅当 $\epsilon_t - r_{\text{adm}} \le \rho_{\text{in}}(\mathcal{Q}_\cap)$，即 $\epsilon_t \le r_{\text{adm}} + \rho_{\text{in}}(\mathcal{Q}_\cap)$。
- **情况 B（$\epsilon_t < r_{\text{adm}}$）**：因 $\mathcal{Q}_\cap \ne \varnothing$，取 $q^* \in \mathcal{Q}_\cap$ 并令 $u = q^* - \hat{t}$，则 $\mathcal{B}(\hat{t}+u, \epsilon_t) = \mathcal{B}(q^*, \epsilon_t) \subseteq \mathcal{B}(q^*, r_{\text{adm}}) \subseteq \mathcal{Q}_\cap \oplus \mathcal{B}(0, r_{\text{adm}})$ 恒成立；同时显然 $\epsilon_t < r_{\text{adm}} \le r_{\text{adm}} + \rho_{\text{in}}$。两情况合并即证。$\square$

### 3.3 推论 1：视觉-力觉四相区相图（Modality Complementarity Phase Diagram）

记 $\Gamma_V, \Gamma_F, \Gamma_{VF}$ 分别为仅视觉集合 $\mathcal{U}_V$、仅力觉相容集 $\mathcal{U}_F(\tilde{w})$、以及联合相容集 $\mathcal{U}_{VF} = \mathcal{U}_V \cap \mathcal{U}_F(\tilde{w})$ 在定理 2 下的最大柔顺公共裕度，工艺安全门槛为 $d_{\text{safe}} > 0$。在参数空间 $(c,\, \epsilon_{t,V},\, \epsilon_{\theta,V},\, \mu)$ 上，系统自然划分为**四个可事前预测并可在真机实验验证的物理相区**：

| 相区 | 数学判据 | 物理机制与在线策略动作 |
|---|---|---|
| **相区 I：视觉充分区** | $\Gamma_V \ge d_{\text{safe}}$ | 视觉精度已落入柔顺捕获界内（如 $c=3\text{ mm}$ 宽松夹具），直接执行视觉+导纳即可，无需复杂融合 |
| **相区 II：力觉充分区** | $\Gamma_V < d_{\text{safe}},\; \Gamma_F \ge d_{\text{safe}}$（且定理 1 满足单模式可分） | 视觉误差超界，但单次首触 6D 力矩已唯一确定接触模式与纠偏方向 |
| **相区 III：必须视觉-力觉融合区** | $\Gamma_V < d_{\text{safe}},\; \Gamma_F < d_{\text{safe}},\; \Gamma_{VF} \ge d_{\text{safe}}$ | **核心创新区**：纯视觉误差大于间隙必撞边，纯力觉因摩擦锥/多模式或偏航不可观存在歧义，但**交集 $\mathcal{U}_V \cap \mathcal{U}_F$** 消除歧义，SOCP 一次解出安全纠偏目标 |
| **相区 IV：必须主动消歧/调平区** | $\Gamma_{VF} < d_{\text{safe}}$ | 3D 倾角损失过大或接触模式严重重叠，触发**单步确定性动作**（高位调平 $\psi\to 0$ + 沿最大模式分离方向微探触），随后重算相区 |

> **审稿人最喜欢的亮点**：用这套四相区相图，你可以**直接解释之前所有历史实验的成败**——V5 圆销与 V6/V7 3 mm 大间隙之所以单模态拿 100%，是因为它们落在相区 I/II；而把实机工装间隙收到 **0.3–0.5 mm** 时，D435i 的手眼误差（1–2.5 mm, 2–4°）与 XJC 的力矩摩擦不确定性恰好把系统推入**相区 III（必须融合区）**！

---

## 4. 定理 3：50 Hz 离散延迟导纳的无源性、异步视觉无冲击调制与力锥安全滤波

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

| 论文核心论点 | 对应数学定理 | 仿真验证（`assembly_lab`） | Doosan M0609 实机验证 |
|---|---|---|---|
| 多接触模式力矩反演误差与可辨识条件 | **定理 1** | D 件柱端 vs 槽口接触力臂反演误差包络验证（覆盖原 `height` #12/#13/#25） | XJC 标定 $(\epsilon_f,\epsilon_\tau)$ 后，实测不同接触力下的反演误差与模式判别准确率 |
| 柔顺捕获临界感知精度界与 4 相区相图 | **定理 2 + 推论 1** | 2D 理论相图边界叠加仿真成功率热力图（D 件 + 切角矩形两件零样本验证） | 主件配 **3 档可换间隙槽（如 0.3 / 0.8 / 2.0 mm）**，实测成功率在相变边界处的跃升 |
| 50 Hz 延迟无源性与异步视觉无冲击防卡滞 | **定理 3 + CBF** | 延迟 $d=0,1,2,3$ 步下对比固定低阻尼 vs 能量罐无源变阻尼的力峰与稳定性 | Doosan M0609 + D435i 紧公差（0.3–0.5 mm）5 法对比（纯视觉/固定导纳/螺旋搜索/首触方向/VFAL适配 vs 本方法） |
