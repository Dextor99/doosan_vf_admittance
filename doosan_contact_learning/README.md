# Doosan 视觉力觉接触操作研究

**[操作手册 · PDF 图文版](docs/operation_manual.pdf)　|　[Markdown 命令速查](docs/operation_manual.md)**　新启动的工作台按 F1 直达当前模式的操作说明，可复制启动命令。后续每个任务同步更新两版，维护约定见 [AGENTS.md](AGENTS.md)。

当前从 Python 和 MuJoCo 的三维销孔仿真开始，先检验视觉几何和力觉历史在动作选择中各自的贡献。保留简单几何对中作为后续对照。只有需要接入现有硬件接口或实测性能要求时，再评估 C++。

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
