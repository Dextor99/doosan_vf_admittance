# T21b · 局部坐标与动作契约 v1

依据[路线 B §4.1](implementation_plan_route_b.md#tasks)。[几何与尺度实现](../tasks/local.py)复用 [TaskFrame](../contact_sim/frames.py) 和 [Wrench](../contact_sim/wrench.py)。[离线入口](../experiments/local_actions.py)读取 T21a 三个 debug 样例，保留全部候选以检查表示。筛选权限仍归 screen。坐标核验不改变允许集合。

## 坐标与动作字段

| 字段 | 约定 |
| --- | --- |
| origin_world_m | 任务原点在世界中的位置 o，单位 m |
| axes_world | 右手正交矩阵 R，三列依次为局部 X、Y、Z 在世界中的方向。点满足 pW = o + R pL，逆变换为 Rᵀ(pW − o)。向量只乘 R 或 Rᵀ |
| description.frame | peg_task、surface_local、slot_local，依次对应插销、曲面和就位 |
| action_pivot | center 表示工件或工具中心。动作增量作用于中心参考。视觉估计点和力矩参考点分别登记 |
| description.reference_point | 力矩参考点分别为 peg_upper_end、tool_wrist、part_wrist。原始腕力已经在局部系表达，不重复旋转 |
| action_id、delta | 候选编号及局部六维增量，前三维沿任务轴平移 m，后三维为右手旋转向量 rad |
| description.scale_m、scale_rad | 示例平移尺度依次为 0.0001、0.0002、0.00008 m。V1 转动尺度为零 |
| description.dof_mask | 固定整数数组 [1,1,1,0,0,0]。非零转动、错误掩码、非正平移尺度和非有限量均拒绝 |
| normalized、recovered | 平移除以尺度得到无量纲值，再乘回尺度。屏蔽维始终为零，跳过除法 |
| world、inverse、error_m | 两个三维向量各乘 R 得到世界增量，各乘 Rᵀ 还原。误差取两条还原路径的最大绝对分量差。V1 转动恒零，因此误差单位为 m |

## 方向与反例

- 插销以孔口为原点，局部三轴沿世界 +X、−Y、−Z。局部 +Z 推进。
- 曲面以估计内法向为 +Z，路径切向在法平面的投影为 +X，+Y = Z × X。推进沿 +X。法向与名义内法向点积须为正。零方向、近共线切向及相邻坐标系转角过大时拒绝。转角用相对旋转矩阵的迹检查。默认 30° 是本次排错值，后续须按采样间隔和路径确定。示例切向 (1,0,0.2)，内法向 (0.2,0,−1)。
- 就位以名义槽位轴构造坐标，示例键向沿世界 +Y，进入轴沿 −Z。对称阶数 n 由工件定义，偏航误差按 2π/n 取最短有符号余差。D 形件 n=1，翻转半圈仍有 π 偏差。只有二重对称示例 n=2 才等价。这里仅检查绕槽轴的偏航。
- 数学探针采用固定任务基下的空间增量，中心平移 RΔp，姿态 Q 更新为 Exp([RΔθ]×) Q。绕自身中心左乘，不绕世界原点公转。先将工具 X 朝向世界 +Y，再绕插销局部 X 正转 π/2，结果指向世界 +Z。该探针不进入 V1 候选或执行器。
- 在同一世界系换点，M新 = M旧 + (p旧 − p新) × F，再将 F 和 M新 各乘 Rᵀ。反向先转回世界系再交换新旧点。10 mm 的 +X 力臂配 ±2 N 的 Y 向力得到世界 Z 力矩 ±0.02 N·m，插销局部 Z 符号相反。纯力偶与换点无关。镜像矩阵 H 下力按 HF 变化，力矩按 −HM 变化。镜像不能用作右手旋转矩阵。

## 2026-12-22 · Linux 验收

[手册第 23 页](operation_manual.pdf#page=23) · [专项测试](../tests/test_local_actions.py) · [运行清单](../outputs/local_actions/20261222T015235_116773Z_bd84f53126a6/manifest.json) · [动作明细](../outputs/local_actions/20261222T015235_116773Z_bd84f53126a6/actions.json) · [反例](../outputs/local_actions/20261222T015235_116773Z_bd84f53126a6/probes.json) · [独立重复](../outputs/local_actions/20261222T015235_372119Z_156ba73853b1/summary.json)

- 清单沿用 split_v1.json，分组种子 37。插销为历史仿真片段，曲面和槽位的观测及世界几何均为手写例。固定三个任务描述，改变轴、力方向、参考点、对称阶数与非法输入。无随机扰动和新模型。新增物理回合、分支、干预、正式独立家族及区组均为零。
- 8 个候选的平移还原最大误差为 6.78×10⁻²¹ m，低于 10⁻¹² m 判据。四个预期拒绝为法向翻转、零切向、90° 相邻跳变、屏蔽转动非零。两次运行的 actions.json、probes.json 与 summary.json 逐字节相同。
- [回归日志](../outputs/viewer/t21b_tests.log)包含单轴、镜像、力臂、纯力偶、等价朝向、尺度、掩码和 F1 入口。T21b 仅通过离线坐标与动作表示核验，曲面和就位真实环境、姿态控制与载荷模型均未验证。
- 下一项 T22 先按 [T21 分组报告](../outputs/split/20261222T012321_809358Z_d4eec8c9dbc3/group_report.csv)检查来源。拟合和残差校准仍为空，需先设计独立的插销初态家族并冻结用途，禁止重用 debug 样例。
