# T21a · 三任务决策接口 v1

依据[路线 B §4.1](implementation_plan_route_b.md#tasks)，本项验证同一套调用方式和数据边界。所有目标、接触带、尺度和筛选常数均为接口测试值。尚未辨识模型、校准载荷、实现 T26 正式候选或计算物理任务终点。

## 调用和可见字段

[三任务入口](../experiments/task_interfaces.py)只读取 [T21 清单](../configs/split_v1.json)中的三个 debug 样例。先检查分组，再通过 sample 追溯数据。读取清单和评分轨迹的权限留在实验入口。在线数据使用冻结记录和元组，策略接收以下逐层缩小的字段集合。

| 接口 | 输入、输出和约束 |
| --- | --- |
| [task.describe](../tasks/task.py) | 按任务种类查固定描述。输出 frame、reference_point、局部目标 target_m、单位推进轴 advance_axis、目标接触带 contact_n、scale_m、scale_rad 及 dof_mask。无工件编号、预设偏差、未来曲率或评分字段。 |
| [observe](../tasks/interfaces.py) | 输入三路消息、决策步、步长、时效配置、单位、坐标及参考点。复用 [T21 投影](data_contract.md)，只保留已到且有效的消息。输出坐标与参考点、视觉 tip_m 和 half_width_m、腕力 wrench_history 与 relative_s、反馈 reference_m 与 error_m、视觉/腕力/位姿 ages_s 和 skew_s。失效返回 None。 |
| propose | 描述和观测生成 advance、可选 correct、retreat。前三维平移 m，后三维转动 rad 清零，掩码 111000。纠偏取横向估计与目标之差的最大绝对分量，按局部轴序破平。曲面法向改用 −Fz 与接触带比较。零纠偏不重复编号。观测缺失返回空集，坐标或换点不符报错。 |
| screen | 重新核对同一描述和观测生成的候选集合，包含编号和增量。输出每项允许位、余量和拒绝理由。默认 invalid_model。只有 fixture_step_v1 和 fixture_cal_v1 组合演示正路径，余量为 1.1 倍示例步长减平移模长，负值拒绝。观测失效、版本不符或空集退出。 |
| rank | 仅在允许项上逐项调用标量预测函数。返回编号与有限分数、选中编号或退出原因。默认使用沿推进轴的位移除以步长，平分取字典序最小编号。示例省略概率，不解释为已学习收益。 |
| execute | 依据本次筛选结果重新查选中编号，只取登记的动作值。无效时无输出参考。对所有排序方法，统一从反馈中的参考位置线性插值四步，记录 reference_only 和 dry_run。没有控制器反馈、物理时间或实机动作。 |
| [evaluate](../tasks/evaluation.py) | 单独输入非空的独立逐步测量序列，每步提供合格进度 [0,1]、非负增量代价、终点合格位和异常原因。输出终步及峰值进度、总成本、完成位和首个异常。任一步异常优先于终步达标。具体任务的几何、覆盖、保持和释放判定由后续独立测量提供。 |

排序输入顺序由 FEATURES 固定并存入 examples.json。第 1～6 项为动作，第 7～12 项为掩码，第 13～14 项为无量纲推进和余量，第 15～17 项为估计点 m，第 18～23 项为最新腕力 N 和力矩 N·m，第 24～26 项为三路帧龄 s。腕力历史保留在观测层。实验入口的来源摘要、行号、路径、分组、未到消息及离线结果均不作为特征。

## 2026-12-22 · Linux 验收

[命令及预期读数](operation_manual.pdf#page=22) · [专项反例](../tests/test_task_interfaces.py) · [运行清单](../outputs/task_interfaces/20261222T014246_629381Z_decac6d14285/manifest.json) · [三任务调用结果](../outputs/task_interfaces/20261222T014246_629381Z_decac6d14285/examples.json) · [独立重复](../outputs/task_interfaces/20261222T014246_853602Z_5a873eac917a/summary.json)

- 保持三份 T21 来源不变。插销为第 2120 步的仿真观测，曲面与就位各一条手写样例。均为排错用途。分组种子 37，接口无随机抽样。代码及依赖见清单。可用于正式分析的独立家族和区组均为零，新增物理回合、分支、干预及扰动均为零。
- 默认三次 invalid_model。测试替身下插销、曲面、就位分别产生 3、2、3 个候选，两个纠偏因步长被拒。六个允许项进入排序，三次选中 advance。两次独立运行的 examples.json、offline_fixtures.json 和 summary.json 逐字节一致。
- 改变预设偏差、编号、评分字段及未到消息不改变当前选择。改变已到估计会反转就位纠偏，改变法向反力会切换曲面调整。过期、单位及坐标错误、候选篡改、无效校准、非有限分数和被拒动作均有反例。
- [独立评分样例](../outputs/task_interfaces/20261222T014246_629381Z_decac6d14285/offline_fixtures.json)只改变终步异常，完成位随过载由真变假。回退测试区分峰值和终点。这些样例与观测片段无监督关联。
- [Linux 全套回归](../outputs/viewer/t21a_tests.log)通过 110 项，含七项专项测试和工作台 F1。继续 T21b 核验坐标、换点和动作尺度。拟合、校准来源仍缺，暂不进入 T22。没有训练、接入新环境或使用最终留出。
