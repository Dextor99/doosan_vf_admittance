# 路线 B 数据契约 v1 · T21

适用于 Linux 离线决策记录。原始来源只读。UTF-8 CSV，首行为字段名，后缀 _json 为 JSON 对象或数组。空单元格表示未知或不适用，零是实测或计算值。禁止 NaN、无穷、未登记字段及重复键。时间 s、长度 m、角度 rad、力 N、力矩 N·m。控制步、设备时间和统一秒分开，仿真没有设备时间。表结构升级须改 schema_version。

## 身份、分组与可见性

六表共同前缀为 schema_version（整数 1）、run_id、task_id、episode_id、group_id、split_role（非空文本）。task_id 为 peg、surface 或 placement。episode_id 在本次清单全局唯一，后续 ID 都用运行和回合限定。手写样例标 synthetic_fixture，只进 debug。身份、路径、来源行、用途、序号、时钟、家族、方法及随机种子只用于索引。外键必须继承整套前缀。

先登记父轨迹再取窗口。parent_id、part_id 在清单全局共享，跨来源先登记规范实体名。fixture_family、initial_family 按任务限定。镜像、加噪和候选沿用父号。连通分量内所有成员同用途。缺关键 ID 的关联组整体隔离，空值不互连。名义仿真工件 ID 由清单显式登记，只代表复用的模拟对象。严禁用同一个通用任务名代表所有工装。

debug 和 diagnostic 分别用于排错和诊断，test_ood 与 test_id 为预留测试。剩余用途为 model_fit、residual_cal、policy_train、validation。拟合、校准、策略训练与验证必须分组。归一化、缺失处理与特征筛选只在训练组拟合。严格留一使用单独 split_id，目标任务不参与拟合、校准或调参。locked_role 冲突时停止，保留关联链。增量清单须带全量旧记录和 previous_run，继承旧用途。

## 六表

- episodes.csv 主键 episode_id。实体字段见上，block_id、method、setup_version、termination 为文本，qualified 为 0/1，elapsed_s 为非负秒。source_kind、source_run_id、source_line 标识原始数据及行号。原轨迹未给出任务评价时，终止、合格与耗时留空。
- samples.csv 主键 episode_id + decision_id。decision_step 为整数，dt_s 为正步长，decision_s 为统一时间。units_json 指明 SI，frame 为局部右手系，reference_point 为载荷换点位置，clock_map 为时钟映射版本。frames_json 是本决策实际使用的观测消息索引及值副本，按视觉、腕力、位姿三路记录。visible_json 仅保存下节白名单。原始流、仿真真值与监督数据分开，不能把整行交给模型。
- snapshots.csv 主键 snapshot_id，decision_id 指向同回合样本。step 是截取物理步，stage、model_sha256、state_sha256、disturbance_clock、controller_version、sensor_version 为审计文本。截取步和决策步不能互换。无快照的在线记录仅保留决策状态 ID。
- candidates.csv 主键 snapshot_id + action_id。action_json 为三平移和三转动，mask_json 为六个 0/1，屏蔽维为零。progress 和 tolerance 为无量纲非负数，margins_json 为分通道余量，allowed 为 0/1，拒绝时提供 first_rejection。
- branches.csv 主键 snapshot_id + action_id + disturbance_id + continuation_id，指向已登记候选。p1、ph 为 [0,1] 累积进度，rollback_m、peak_n、impulse_ns 为非负值，violation、E、diagnostic_only 为 0/1，Y、A 为无量纲收益。拒绝项仅可仿真诊断。无未执行实机分支，不补造收益。
- decisions.csv 主键 decision_id + method。allowed_json 为允许动作 ID 数组，choice 为选中 ID，score 为预测收益，probability 在 [0,1]，timeout 为 0/1，elapsed_s 非负，exit_reason、model_version、feature_version 为文本。无选择时预测值可空，说明退出原因。

## 输入构造

每条消息的 channel、clock、seq 定位原始流。sampled 和 received 为整数物理步，乘 dt_s 换算统一秒。valid 为布尔值。只用有效且采样步 ≤ 接收步 ≤ 决策步的消息，腕力和位姿禁止同一步回流。最新帧过期即不可用。真实腕力历史按采样步升序，另计跨度。选入的序号不可重复。

- 视觉仅允许 tip_m、axis、half_width_m 三维向量及 residual_m、half_angle_rad 标量，代表估计点、单位轴、半宽、残差与半角。手写样例使用同一局部工具点表示。
- 腕力 wrench 依次为 Fx、Fy、Fz、Mx、My、Mz。位姿 center_m、velocity_m_s、reference_m、previous_cmd_m、error_m 均为三维向量，跟随差重新按实际反馈减参考计算。
- 白名单另含三路帧龄、腕力各帧相对时间及跨度、三路最新采样时间差。禁止真实误差、真值中心、未来位置与峰值、终点、标签和索引。后续扩展任务描述和约束须先登记来源。
- T18 旧档按 observations.jsonl 的行和消息序号关联 timing_audit.csv，source_line 从 1 开始。只保留实际使用记录，未到消息仅供审计。旧档无滤波前腕力原值和设备时钟，不能逆推。新增采集须另存原始滤波前流、设备时间和时钟映射。T21 为决策片段验证，后三类动作表及快照表只建表头。

## 清单使用边界

在 configs/split_v1.json 的副本中登记来源。test_ood、test_id 分别列出 [task_id, fixture_family] 对。追加数据须沿用 split_id 和留一设置，previous_run 指向上次成功目录。分配按连通组计算，用固定种子消除输入顺序影响。禁止为凑齐用途拆分单组。T20 只作 debug，T31 只作 diagnostic。登记父轨迹不要求打开留出数据。

旧 sensors 片段固定为 debug。手写数据从存档 config.json 按 episode_id 回查。samples.csv 的 frames_json 保存本次选用的消息，visible_json 仅保存白名单值。不能把整行或原始帧直接送入策略。旧数据缺失的设备时间、滤波前流和终点均未补造。

<a id="acceptance"></a>
## T21 验收记录 · 2026-12-22

按 V5 §3.4 顺序复核，命令见[操作手册第 21 页](operation_manual.pdf#page=21)。

1. 插销来源为 outputs/sensors/20261221T120423_693619Z_c8bb96ec264d 的 observations.jsonl 第 54 行。决策步 2120，视觉序号 25、腕力 521～528、位姿 264。对应最新帧龄 60、4、4 ms，腕力跨度 14 ms。反馈减参考约为 [−0.00000346937, 0, −0.000391454] m。证据只覆盖仿真。
2. [字段测试](../tests/test_data_contract.py)覆盖三任务，注入单位、无效数、主外键、用途和孤立分支错误，核对定位。曲面与异形件仅用手写值，动作表关联另用测试数据检查。
3. [分组测试](../tests/test_split.py)复核乱序、派生数据和追加冲突。[组数表](../outputs/split/20261222T012321_809358Z_d4eec8c9dbc3/group_report.csv)列出三任务各用途，跨用途共享实体为零，missing 待补采。
4. 100 ms 时可用采样 70 ms、到达 90 ms 的 A，帧龄 30 ms。采样 95 ms、到达 110 ms 的 B 不可见。过期 A 无效。
5. 改动已到消息影响相应输入。改动未到消息、真值误差、标签及路径，当前输入不变。
6. 记录器摘要覆盖 policy、tasks 和分组配置。[首轮](../outputs/split/20261222T012321_809358Z_d4eec8c9dbc3/validation.json)和[独立重复](../outputs/split/20261222T012321_856317Z_5565c7908c4f/validation.json)的分配、来源、组数与校验一致。[预期失败](../outputs/split/20261222T012321_951657Z_bcecc7367d77/conflicts.csv)保留 A 经工件连接 B、B 经父轨迹连接 C 的用途冲突链，未发布分组。
7. [Linux 回归](../outputs/viewer/t21_tests.log)全部 103 项通过，包含 13 项专项测试及工作台 F1。三个 debug 组，开发组为零。未使用最终留出。T21a、T21b 待实施，T22 仍需插销拟合和校准的独立来源。
