# Doosan V6.0 研究包

从 Doosan_V60_Execution_Plan.md 第 1、4、10 章开始。任务表为 UTF-8 BOM 编码，供 Excel 或飞书导入，建议将编号和建议周次按文本导入。图 Doosan_V60_Geometry.png 对应第 3、4 章。包内没有机器人发令接口，也没有项目原始轨迹或仿真器。

## 一　离线复核

在解压后的目录内运行。参考环境为 Python 3.12.16，版本见 requirements.txt。离散动作检查只用 Python 标准库。数学原型需要 NumPy 与 SciPy。仅重新绘图时需要 Matplotlib 和 Noto Sans CJK 字体，脚本顶部 font 可改为本机可用字体。若当前环境未装依赖，可在独立虚拟环境内执行以下命令。

```bash
python -m pip install -r requirements.txt
python verify_v60.py --out check_01
python frontier_menu.py menu_example.json
python -m unittest test_menu -v
python audit_doosan_v54.py --self-test
python plot_v60.py check_plot.png
```

check_01 和 check_plot.png 应使用新名称。参考值在 reference_run 下。几何脚本默认角度为度，长度为 mm。summary.json 内含角度扫描、最优解、投影与随机对照。d_margin.csv、conflicts.csv 对应计划第 3 章两张表。浮点差异在不同版本或硬件上需检查容差。核验脚本内的 1+无穷范数成本与投影通道只供数学测试。

## 二　把已有离散分支结果带入模型

menu_example.json 是最小合成表，成本与 D 形连续 LP 算例各自独立。每次调用只处理一个历史、一个观测方案、一套剩余预算和一套一致的时间单位。程序使用闭区间和预算小于等于规则。

| 字段 | 含义 |
|---|---|
| units | 成本单位标签。真实数据建议用统一的整数时间刻度 |
| budget、sensing_cost | 当前总剩余预算和先支付的观测成本。若成本依赖情景，把变化部分加在对应行的后续成本中 |
| actions | 后续可选的相同动作库，有固定顺序。动作应包含完整后续控制约定 |
| states[].id | 同一历史仍相容的情景标识，保持唯一 |
| states[].box | 每维观测的闭区间数组，所有情景维数相同。无观测时用空数组。可观测的离散掩码可按不同精确标签编码。若某维缺测，不得使用隐藏真值 |
| states[].costs | 对应每个动作的后续成本。非负数字代表模型内通过所需成本，字符串 fail 代表确定失败，JSON null 代表未测或无法判定 |

示例三个状态共享观测，每对状态都有共同动作，全部合起来无解。结果应为 INFEASIBLE。把 C 的观测区间改为 [[1.01,2]] 后，预算 6 下可行。若区间仍为原值，只把 C 的第一个动作由 fail 改为 null，则应返回 UNKNOWN。脚本返回最坏相容组的一个示例及对应成本界，未枚举完整在线策略。若观测维数大，使用 --max-cells 限制枚举，超过限额返回 UNKNOWN。

接旧工程时，先确定相同历史和相同感知动作，按情景、动作、固定后续控制整理长表，再转为上述格式。一次随机成功不能认证整个情景，过去因截止截断的轨迹不能推断新预算下的通过时间。未枚举的反事实记 null。实测统计成本需标明分位数或场景来源，输出适用范围限于输入模型。

## 三　复核历史基线

audit_doosan_v54.py 为既有只读审计脚本。真实归档和项目环境齐备后按计划第 6.1 节运行。只有 --self-test 不依赖原项目数据。切勿把合成自测当作项目原始轨迹审计、动力学实验或设备验证。正式留出与现场试验按计划第 7–9 章单独登记。

SHA256SUMS 供核验包内文件。Linux 可在解压目录用 sha256sum -c SHA256SUMS 核对。
