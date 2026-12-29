# Doosan 接触仿真操作手册

## 快速启动

**2026-12-29**　辨识 106 · 装配 107–114 · 实验 115–132 · 通信 133 · Windows 134–138 · 手眼 139 · 协议未冻结

### 第一次打开

按 Ctrl + Alt + T 打开终端，执行下面两行。点击顶部「实验中心」可运行论文仿真。

```bash
cd /home/hzy/Code/Doosan/doosan_contact_learning
./run_assembly.sh
```

已配好虚拟环境。以下命令从项目目录执行，无需连接机械臂。

### 直接打开指定界面

| 想做什么 | 复制这一条命令 | 操作方式 |
| --- | --- | --- |
| 通用装配与测力 | ./run_assembly.sh | 拖动工件，空格仿真 |
| 论文与自建实验 | ./run_assembly.sh --center | 选择示例参数，运行实验 |
| V7 六自由度与柱高 | ./run_assembly.sh --center | 见第 124–132 页 |
| T06 看空场位置跟随 | ./run_viewer.sh | 空格播放 |
| T07 手动试直孔碰撞 | ./run_viewer.sh --probe | 拖动滑块 |
| T08 看同轴动态插入 | ./run_viewer.sh --bore | 空格播放 |
| T09 看倒角接触 | ./run_viewer.sh --chamfer | 点深度预设 |

### 下次在哪里查

按 F1 直达当前章节，可复制启动命令。Esc 关闭手册。也可执行下方命令。

```bash
xdg-open docs/operation_manual.pdf
```

### 阅读顺序

第 2 页查操作与读数，第 3 至 6 页演示 T06 至 T09。第 7 至 9 页查回放截图、命令数据、故障排查。第 10 至 13 页查六维载荷、数值敏感性、固定导纳和闭环对照，第 14 至 17 页查快照恢复、动作分支、三路观测和时序。第 18 至 20 页查 T20、终深与历史测量、路线 B。第 21 至 24 页查分组校验、接口、坐标与动作、插销采集。第 25 至 29 页查载荷辨识、物理尺度、双标签、扩展辨识和残差校准。第 30 至 33 页查载荷包络、解析界、动作域和峰值校准，第 34 至 36 页查误差分解、动作差和筛选，第 37 至 41 页查基线、前瞻、分支、收益和终点，第 42 至 49 页查匹配、初评、复测、曲面、R4、可测性、倾角和就位。第 50 页查停止追溯，第 51 页查工装设计，第 52 页查 V5.2 复核，第 53 页查 T39 独立回合，第 54 页查先导与冻结，第 55 页查插销时域和 T45，第 56 页查自由推进，第 57 页查三平移，第 58 页查单轴调姿，第 59 页查双向倾角，第 60 页查路径决策，第 61 页查导纳与量测，62–78 页查消融、导纳与纠偏，79–82 页查反事实、现场表与连续恢复。

## 通用操作与读数

### 鼠标和键盘速查

| 使用位置 | 操作 | 作用 |
| --- | --- | --- |
| 装配力学 | 左拖 / 右拖工件 | 移动 / 旋转，Ctrl+Z 撤销 |
| 装配与实验参数 | 输入 / 点上下箭头 | 精确设值 / 步进微调 |
| T06–T09 三维视图 | 按住左键拖动 | 旋转观察方向 |
| 三维视图 | 按住右键拖动 | 平移视野 |
| 三维视图 | 滚轮 | 放大或缩小 |
| 视图上方 | 正视 / 俯视 / 复位 | 看深度 / 看偏心 / 恢复默认视角 |
| 任意模式 | R / F1 | 复位相机 / 打开手册 |
| T06、T08 | 空格 / Home | 播放或暂停 / 回到起点 |
| T06、T08 | 左右方向键 | 后退或前进一个物理步 |
| T06、T08 | 拖动进度条或点击曲线 | 暂停并定位到相应时刻 |
| T07、T09 | 拖动右侧方形图中的点 | 同时调整 X、Y 偏移 |

速度框可选 0.1、0.25、0.5、1、2 倍速，默认 0.25 倍。勾选「循环」可反复观察。倍速只改变回放速度。换模式后会重新定位，想保留当前画面时先点「保存截图」。

### 先确认坐标和单位

世界系 W 原点在板厚中心。任务系 T 原点在孔口，正 Z 指向孔内，沿世界系负 Z 推进。两组坐标轴可以独立开关。默认几何下，销尖深度等于 17 mm 减去圆销中心高度。

| 中心高度 Z | 销尖深度 | 含义 |
| --- | --- | --- |
| 20 mm | −3 mm | 在孔口上方 |
| 17 mm | 0 mm | 到达孔口平面 |
| 12 mm | +5 mm | 销尖低于孔口 5 mm |

### 区分几种力

Z 伺服力来自执行器，空场运动也会有读数。静态界面用 mN 显示侧向合力，红点表示接触，橙色箭头只表示受力方向。CSV 使用 m、s、N。1 mm = 0.001 m，1 mN = 0.001 N。

当前模型为固定姿态的三平移轴圆销。正深度只表示轴向位置。静态穿入量和约束力不能直接当作真机腕部载荷。

## T06　空场位置跟随

从 1.04 秒开始，观察跟踪误差较大的时刻。

```bash
./run_viewer.sh --time 1.04
```

![T06 空场位置跟随](assets/t06.png)

### 操作一次

1. 点击「正视」，勾选「轨迹与孔口」。金色点标记销尖，白色虚线是经过的路径，橙色虚线环标记虚拟孔口。这个场景没有实体孔壁。

2. 按 Home 回到起点，勾选「循环」，以 0.25 倍速播放。观察前 2 秒推进、最后 0.2 秒保持。按空格暂停，用左右键逐步检查。

3. 点击右侧曲线中段。在默认配置下，1.04 秒对应第 1040 步，跟踪误差约 0.3569 mm。接触点数应保持为 0。

### 如何读图

上两图对比实际中心高度、世界系 Z 速度与连续参考。下图是下发位置指令与实际位置之差的三维模长。默认指令每 20 ms 更新，积分每 1 ms 一步，曲线中的细小起伏可以逐步查看。

需要保存完整实验时使用第 8 页的 T06 命令。仅打开窗口会在内存中计算默认轨迹。

## T07　直孔静态接触

用同一深度比较同轴和偏心状态，熟悉接触点及受力方向。

```bash
./run_viewer.sh --probe
```

![T07 直孔静态接触](assets/t07.png)

### 操作一次

1. 点「同轴」。默认深度回到 5 mm，X、Y 均为 0。此时应显示「无接触」。切到俯视，查看圆销和内壁间隙。

2. 点「+0.6 mm」。此时偏移超过径向间隙 0.5 mm。勾选「接触力」查看红点和橙色箭头。点「−0.6 mm」观察接触侧变化。

3. 保持偏心，把销尖深度拖到负值。圆销位于孔口上方，接触消失。再向下推进，观察从无接触到触壁的变化。

4. 用右侧下拉框切换 32 段、64 段和接缝朝向。切换工装会保留当前销位置和相机，方便比较接触点数量。

### 操作提示

方形图虚线圈代表名义径向间隙。X、Y 各可调 ±1 mm，销尖深度范围为 −5 至 10 mm。这里每次改变位置都会重新求解静态接触，没有播放条。默认预设按钮同时重置 Y 和深度。

## T08　同轴动态插入

从 1.6 秒打开，可直接看到销尖已进入直孔。要从头观看，去掉 --time 1.6 或按 Home。

```bash
./run_viewer.sh --bore --time 1.6
```

![T08 同轴动态插入](assets/t08.png)

### 操作一次

1. 点「正视」，打开「销尖轨迹」。孔壁半透明，金色点表示销尖。按 Home，然后按空格播放。

2. 在 0.89 秒附近暂停，用左右键逐步观察。默认 1 ms 积分下，首次出现非负深度的采样时刻约为 0.891 秒。右侧阶段从「接近」变为「孔内」。

3. 定位到末端 2.2 秒，查看深度约 +5 mm、接触点数为 0。此时系统处于「保持」。

### 为什么两条曲线重合

T08 上两图对比直孔和空场的实际高度与速度。圆销与孔完全同轴且留有径向间隙，两组轨迹应该重合。下图仍显示指令跟踪误差，该误差可以大于零。

要复查指定实验，使用第 7 页的「打开运行记录」。想观察偏心触壁，可切换到 T07 或 T09。

## T09　倒角接触检查

比较圆销从宽口进入斜面、再进入直壁时的接触变化。

```bash
./run_viewer.sh --chamfer
```

![T09 倒角接触检查](assets/t09.png)

### 依次点击三个深度按钮

先点「+0.6 mm」恢复 X 偏移和 Y = 0。选择 32 段、+X 对准面中心。使用下方三个深度按钮，保持横向偏移不变。

| 点击按钮 | 观察重点 |
| --- | --- |
| 入口 0 mm | 入口直径 13 mm，圆销在宽口处无接触 |
| 斜面 0.95 mm | 红点出现在收窄处，观察斜面受力方向 |
| 直壁 1.2 mm | 销尖越过 1 mm 倒角，检查直孔段接触 |

### 进一步比较

点击「同轴」再点「斜面 0.95 mm」，接触应消失。重新设置 +0.6 mm，切换面中心和分段接缝，比较相同位置的接触点。右侧虚线圈仍按下方直孔的径向间隙绘制。

界面用于手动静态检查。连续推进数据由 T09 命令行实验生成，查看 approach.csv 和 figures/forces.png。静态侧向合力与动态约束力峰值的单位、分量及求解条件均有差异。

## 回放历史实验与保存截图

### 方法一　从窗口打开

点击右上角「打开运行记录」，进入 outputs/approach_free 或 outputs/approach_bore。选中一次已完成运行的时间戳文件夹，点击确认。选择包含 manifest.json 的那一级，界面会识别模式。

| 记录 | 选择目录时应看到的文件 |
| --- | --- |
| T06 空场 | manifest.json、config.json、model.xml、samples.csv |
| T08 直孔 | manifest.json、config.json、model.xml、tracking.csv |

### 方法二　直接回放已归档的基准

下面两段可独立复制。要看其他记录，把 run 的值换成实际目录。使用 --run 时让程序自动识别模式，--time 以秒计，可省略。

```bash
run=outputs/approach_free/20261221T075205_955079Z_6e5fc9ba1ce1
./run_viewer.sh --run "$run" --time 1.04
```

```bash
run=outputs/approach_bore/20261221T081552_581987Z_8a41f95ce1d4
./run_viewer.sh --run "$run" --time 1.6
```

回放时程序检查配置、模型、采样表摘要及时间轴。T07、T09 的扫描目录没有回放入口。请在文件管理器打开相应运行目录的 figures 文件夹和 CSV 文件。

### 保存当前画面

点「保存截图」，窗口标题会显示保存路径。也可执行下列命令，前两条分别保存 T08 指定时刻和 T09 默认静态画面后退出，最后一条打开截图目录。

```bash
./run_viewer.sh --bore --time 1.6 --snapshot
./run_viewer.sh --chamfer --snapshot
xdg-open outputs/viewer
```

文件名前缀依次为 approach、probe、bore、chamfer，后缀含 UTC 时间。截图只保存 PNG。要一并保存模型、配置和采样数据，使用下一页的实验命令。

## 生成实验数据与复跑

### 每次选择一行执行


```bash
# T01 运行单元测试
.venv/bin/python -m unittest discover -s tests -v
# T02 直孔 49 点检查
.venv/bin/python -m contact_sim.check
# T03、T04 复查坐标、深度与单位
.venv/bin/python -m unittest discover -s tests -p test_frames.py -v
# T05 直孔静态预检
.venv/bin/python -m experiments.peg_debug
# T06 空场跟随
.venv/bin/python -m experiments.approach
# T07 直孔扫描
.venv/bin/python -m experiments.fixture_scan
# T08 同轴推进与空场对照
.venv/bin/python -m experiments.approach --bore
# T09 倒角静态扫描与连续推进
.venv/bin/python -m experiments.chamfer_scan
```

### 在 outputs 下查找

| 任务 | 子目录 | 最常用文件 |
| --- | --- | --- |
| T02 | geometry | report.json |
| T03、T04 | frames | 已归档的 depth.csv、validation.json |
| T05 | peg_debug | samples.csv、summary.json |
| T06 | approach_free | samples.csv、figures/tracking.png |
| T07 | fixture_scan | fixture_scan.csv、figures/fixture.png |
| T08 | approach_bore | tracking.csv、figures/comparison.png |
| T09 | chamfer_scan | fixture_scan.csv、approach.csv、figures/ |

### 用原配置复跑 T08

T05 至 T09 可加 --config 指定配置副本。复跑使用当前代码并新建目录。T08 保留 --bore。

```bash
old=outputs/approach_bore/20261221T081552_581987Z_8a41f95ce1d4
out=$(.venv/bin/python -m experiments.approach --bore --config "$old/config.json")
cat "$out/summary.json"
./run_viewer.sh --run "$out"
```

## 常见问题与版本维护

### 找不到脚本，或提示缺少 Python 模块

确认工作目录。下面的命令可以从任意目录执行，到达项目后列出全部启动参数。若直接执行脚本提示权限不足，可以使用 bash 启动。

```bash
cd /home/hzy/Code/Doosan/doosan_contact_learning
bash run_viewer.sh --help
.venv/bin/python -m pip check
```

### 下拉框缺少新模式，或按 F1 没有反应

升级前打开的旧窗口仍在运行旧代码。关闭旧窗口并重新执行 ./run_viewer.sh。若「打开 PDF」无响应，仍可在内置手册中查阅，或用编辑器打开 docs/operation_manual.md。

### 界面停在起点，或没有播放条

T06、T08 打开时默认暂停，点「播放」或按空格。T07、T09 直接拖动滑块改变位置。--snapshot 会在保存图片后退出。视图移出画面时按 R。

### 记录打不开，或运行失败

只选 T06、T08 的单次运行目录。查看 manifest.json，确认 status 为 completed。若为 failed，查看 stop_reason 和 error.txt。遇到文件校验失败时，保留原记录，使用配置副本重新执行相应实验。

### 远程环境没有图形桌面

交互操作需要可用的桌面显示。若本机 EGL 可用，可以用离屏模式保存截图。第二行在有桌面时执行，包含 Qt 和 OpenGL 交互测试。

```bash
QT_QPA_PLATFORM=offscreen MUJOCO_GL=egl ./run_viewer.sh --probe --snapshot
VIEWER_GUI_TEST=1 .venv/bin/python -m unittest discover -s tests -v
```

### 后续更新

手册固定保存在 docs/operation_manual.md。每个任务完成时核对新增入口、按键、配置、输出、预期现象和问题处理，更新对应章节及首页进度。涉及界面变化时刷新 docs/assets 中的截图。重新生成 PDF 并核对分页。

```bash
.venv/bin/python docs/build_manual.py
```

## T10–T12　六维载荷与四向对照

运行 ./run_viewer.sh --chamfer，在右下角查看世界系 X、Y、Z 三个分量。依次点「+0.6 mm」和「−0.6 mm」，比较横向力符号。力用 mN，上端和销尖两行是力矩，单位 μN·m。T07 也有此面板。

### 复核计算并生成动态数据

```bash
.venv/bin/python -m unittest discover -s tests -p test_wrench.py -v
out=$(.venv/bin/python -m experiments.wrench)
cat "$out/summary.json"
xdg-open "$out/figures/mirror.png"
```

![T12 四向镜像对照](assets/t12.png)

上排横向力反号，下排轴向阻力同向。默认 summary.json 中 direction_passed 应为 true。

### 查找记录

在 outputs/wrench 下选择一次运行。wrench_points.csv 记录接触点，wrench_sum.csv 每步一行，按 case 和 step 关联。w 表示世界系，t 表示任务系。S 取上端面中心，P 取销尖中心，间距 24 mm。CSV 使用 m、N、N·m。模型尚无实体腕部传感器。

```bash
.venv/bin/python -m experiments.wrench --config configs/wrench_original_ccd.json
```

原容差 1e-6 下曾出现横向反力异常，查看 mirror.x.same_sign_steps。默认力觉实验使用 1e-12。运行完成只表示文件写出，方向判定另查摘要。

## T13　数值敏感性扫描

在项目根目录运行。按 F1 后从目录选择本页可查看说明。

```bash
out=$(.venv/bin/python -m experiments.sensitivity)
echo "$out"
cat "$out/summary.json"
xdg-open "$out/figures/sensitivity.png"
```

内存紧张时加 --workers 1。进度见 outputs/sensitivity 下本次运行的 events.csv。

![T13 数值敏感性](assets/t13.png)

### 如何判读

图中取最小碰撞容差，曲线为四向偏置的均值。横轴从左到右依次缩小积分步长。各轨迹的首触、力峰、穿入量、冲量及终深见 sensitivity.csv。单因素对照见 comparisons.csv。

峰值差超过参考值的 5% 或终深差超过 0.05 mm 时，分别标记 peak_flag 和 depth_flag。它们用于发现数值敏感性，不能用作硬件安全限值。

同配置复跑用第一行。第二、三行额外复核 64 段、±X 的两个最小步长。

```bash
.venv/bin/python -m experiments.sensitivity --config "$out/config.json"
dir=outputs/sensitivity_refine/20261221T112450_136970Z_be17f7fab981
PYTHONPATH=. .venv/bin/python "$dir/refine13.py"
```

## T14　固定导纳响应与限幅

### 运行阶跃和撤力实验

在项目根目录运行。工作台按 F1 后可在章节列表查看本页。图表和数据由离线力输入生成。

```bash
.venv/bin/python -m unittest discover -s tests -p test_admittance.py -v
out=$(.venv/bin/python -m experiments.admittance)
cat "$out/summary.json"
xdg-open "$out/figures/response.png"
```

![T14 固定导纳响应](assets/t14.png)

### 对照默认结果

任务系 X、Y 各自施加正、负力，1.2 s 后撤力。0.03 N 时偏移约 0.600 mm。0.25 N 时速度和位移分别受限于 5 mm/s 和 1 mm。撤力 1.2 s 后偏移均小于 1 µm。damping_only 用零刚度检查速度衰减。

### 数据和复跑

本次目录位于 outputs/admittance。response.csv 的每行记录该周期的力输入和周期末的状态，标记速度、位移触限轴。summary.json 汇总恢复、对称和限幅结果。

```bash
.venv/bin/python -m experiments.admittance --config "$out/config.json"
```

## T15　销孔闭环导纳对照

在项目根目录运行。按 F1 可从目录查看本页。实验用四向 0.6 mm 偏移，分别关闭和开启导纳，比较 32 段、64 段及两种接缝朝向。每种工况用 0.5 ms 和 0.25 ms 各跑一次。

```bash
out=$(.venv/bin/python -m experiments.closed_loop)
echo "$out"
cat "$out/summary.json"
xdg-open "$out/figures/comparison.png"
```

![T15 闭环导纳对照](assets/t15.png)

### 读图与查表

橙线为关闭，绿线为开启。图示 +X、32 段、面中心、0.5 ms。上排读侧向力与累计侧向冲量，下排读销中心 X 和销尖深度。开启后终深约 4.985 mm，仍有约 0.501 mm 偏心。

在 outputs/closed_loop 下选择本次目录。pairs.csv 每行一组开关对照，delta 为开启减关闭。steps.csv 比较积分步长。commands.csv 记录各周期反馈和补偿。trace_on.csv 和 trace_off.csv 保存图示轨迹的物理步数据。

### 用原配置复跑

```bash
.venv/bin/python -m experiments.closed_loop --config "$out/config.json"
```

## T16　保存并恢复接触快照

### 生成快照并自动检查

在项目根目录运行。工作台按 F1，从目录选本页。此项为离线验证，无需打开仿真窗口。

```bash
out=$(.venv/bin/python -m experiments.snapshot_check)
echo "$out"
cat "$out/summary.json"
```

实验沿用 T15 的 +X 偏移 0.6 mm、32 段面中心工况。在导纳生效后的浅接触阶段保存快照，保持原仿真连续运行，另从磁盘恢复一条轨迹。逐步比较位姿、速度、指令、接触、载荷与导纳输出，最后核对积分状态。

### 如何判断成功

在 outputs/snapshot_check 的本次目录中查看 contact.npz 和 summary.json。默认 next_step 为 2133，对应 1.0665 s。当前控制周期已累计 13 个物理步，共 40 步。identical_rows 应为 2268，含终端样本，terminal_integration_equal 应为 true。

### 从文件读取并继续一步

沿用上面的终端变量 out。恢复后先调用 samples 取得该步接触与力，首行应该是第 2133 步。每次 restore 都创建独立的模型和状态。

```bash
.venv/bin/python - "$out/contact.npz" <<'PY'
import sys
from contact_sim.snapshot import Snapshot
run = Snapshot.load(sys.argv[1]).restore()
row = next(run.samples(contact_details=True))
print(row["step"], row["time_s"], row["contacts"])
PY
```

### 排查与限制

仅加载本项目生成的可信文件。模型版本不匹配时，在当前环境重新生成快照。若出现轨迹差异，查看报错步号和字段，再运行下列测试。此处检查单一路径，候选动作顺序交换由 T17 验证。

```bash
.venv/bin/python -m unittest discover -s tests -p test_snapshot.py -v
```

## T17　同一接触状态的动作分支

在项目根目录运行。工作台按 F1 从目录选择本页。离线实验沿用 T16 的浅接触点，A 保持原推进，B 从下一控制时刻起分五次沿 −X 共修正 0.125 mm，之后保持修正。两路都开启横向导纳。

```bash
out=$(.venv/bin/python -m experiments.replay)
echo "$out"
cat "$out/replay_diff.csv"
cat "$out/summary.json"
xdg-open "$out/figures/branches.png"
```

![T17 两个动作分支](assets/t17.png)

### 读图与检查

橙色 A，绿色 B。零点为 1.0800 s，阴影为五个控制周期。左上看 X 指令，右上看圆销 X，左下看侧向力，右下看全程剩余插深轨迹。第 2160 步指令和侧向力分开，第 2161 步位置分开。

在 outputs/replay 的本次目录中，contact.npz 是快照，trace_A.csv 和 trace_B.csv 是连续参照。两种顺序共六行对照，equal 均应为 True，状态最大差和合力峰差应为零。两动作间的差异见 summary.json。

若回放失败，打开本次目录中的 replay_diff.csv，按 first_step、first_time_s 和 fields 查首处差异。integration_end 表示该步积分后的状态。程序报错时从终端读取失败目录。

## T18　三路传感观测与延迟队列

在项目根目录执行。工作台按 F1 可查本页。实验沿用 T15 的 +X 工况，记录每次决策时已到达的观测。当前导纳仍用原接触力反馈，模拟观测用于离线检验。

```bash
out=$(.venv/bin/python -m experiments.sensors)
echo "$out"
cat "$out/summary.json"
xdg-open "$out/figures/observations.png"
```

![T18 三路观测](assets/t18.png)

### 查看读数和缺帧

左上为视觉销尖 X，右上为腕力 Fx，左下为销中心轴向跟随误差，右下为最新帧龄。腕力和位姿帧龄均为 4 ms，线条重合。两帧遮挡后视觉在 1.14、1.16、1.18 s 过期，1.20 s 恢复。

outputs/sensors 下本次目录中，observations.jsonl 每行一次决策，timing_audit.csv 可查采样步、接收步和状态。步号乘 0.0005 得秒。默认 110 次决策有 105 次齐备，恢复后 57 次一致。

### 调参和复核

将 configs/sensors.json 另存为 configs/trial.json。将 registration_m 三项清零关闭配准偏差，各噪声标准差清零关闭噪声，history 设 1 只保留最新腕力。周期和延迟应为物理步长的整数倍。

```bash
.venv/bin/python -m experiments.sensors --config configs/trial.json
.venv/bin/python -m unittest discover -s tests -p test_timing.py -v
```

## T19　时序与数据泄漏验证

在项目根目录运行。第一行检查异常帧和快照恢复。后四行复核浅接触时的选择。

```bash
.venv/bin/python -m unittest discover -s tests -p test_timing.py -v
out=$(.venv/bin/python -m experiments.timing)
echo "$out"
cat "$out/summary.json"
cat "$out/comparisons.csv"
```

### 核对选择是否改变

在 outputs/timing 的本次目录查看 before_decision.npz 和 comparisons.csv。每次恢复到第 2120 步求解前，与连续轨迹在 1.060 s 的观测比较。12 行 passed 都应为 True。

| 行 | 改动 | 预期选择 |
| --- | --- | --- |
| baseline | 恢复后原样运行 | test_A |
| 8 组隔离检查 | 改未到帧、注入异常帧或改本步指令 | 均为 test_A |
| 3 组 visible 对照 | 逐路改已到达的视觉、腕力或位姿 | 均为 test_B |

若某行失败，按 observations_equal、features_equal 和 choice_equal 查差异。隔离检查应全为 True，已到达对照应全为 False。选择器仅检验输入隔离，不代表正式策略。

### 追溯每一帧

```bash
head -n 16 "$out/timing_audit.csv"
grep -E 'rejected|simulated_loss' "$out/timing_audit.csv"
```

按 case、channel、seq 查帧。sampled、received、used_step 为采样、接收、使用步号。末项为空表示本行未使用。未到或丢失时接收步号为计划值。腕力第 528 帧在第 2120 步可用，第 529 帧要等到第 2124 步。

| reason | 如何判断 |
| --- | --- |
| not_received / simulated_loss | 尚未到达 / 模拟丢帧，不补样 |
| duplicate / outside_history | 同序号保留首个有效帧 / 晚到且超出历史窗口 |
| future_sample / same_step_feedback | 采样在未来 / 腕力或位姿在同一步回流 |
| clock_jump / wrong_clock | 步号关系异常 / 时钟来源不符 |
| invalid / expired | 有效位为假 / 最新有效帧已过期 |

要查整段轨迹，按第 16 页复跑，在 outputs/sensors 中查看同名审计表。审计包含未到帧的元数据，决策输入只读 observations.jsonl。

## T20　十个快照交换动作顺序

在 Linux 项目根目录运行。工作台按 F1，从目录选本页。默认使用 4 个进程，内存不足时在 experiments.replay_suite 后加 --workers 1。每次新建 outputs/replay_suite 子目录。

```bash
out=$(.venv/bin/python -m experiments.replay_suite)
echo "$out"
cat "$out/summary.json"
cat "$out/snapshots.csv"
head -n 7 "$out/replay_diff.csv"
```

### 如何核对回放

A 沿原参考推进。B 叠加五次等量横移，共 0.125 mm，之后保持。方向取初始偏心的反向，同轴时沿世界系 −X 做探测。两路各自从初态连续积分。随后每次从同一磁盘快照恢复，分别执行 ABA、BAB。每个字母代表一条独立分支。

| 工况 | 数量 | 截取时间 |
| --- | --- | --- |
| 同轴接近、自由进入 | 2 | 0.8065、1.3265 s |
| 正负 X、正负 Y | 4 | 1.0665 s |
| 两个斜向浅接触 | 2 | 1.0665 s |
| 偏载、撤力后 | 2 | 1.3665、1.4865 s |

默认 matched 为 60，逐步比较 127440 行，含 3144 次决策。max_state_abs 和 max_peak_abs_n 都应为零。若失败，查看终端给出的目录，按 replay_diff.csv 的 first_step 和 fields 定位。pending 为待收队列，observation 为当时可见输入。

### 查看动作后果和数值敏感性

```bash
head -n 11 "$out/pairs.csv"
head -n 9 "$out/sensitivity.csv"
.venv/bin/python -m unittest discover -s tests -p test_replay_suite.py -v
```

snapshots 目录按工况存快照、连续参照轨迹和决策观测。pairs.csv 统计首个动作指令至终点的合力峰、侧向冲量、终深和销尖圆面完全落入名义孔腔时的最大深度。delta 为 B 减 A。最后一项仅作几何诊断，未检查保持和违规。

在 32 段面中心、0.5 ms 基础上，分别改 64 段、转到接缝或减半步长。三组只重跑连续参照。sensitivity.csv 中 reversed 表示差值变号，zero_changed 表示一侧恰为零。比较时同时查看差值大小。配置见 configs/replay_suite.json。

## 复核终深判据与历史测量

### 复查 T15 的 32 组导纳开关对照

以下命令读取本机已归档的 T15 数据和旧工程文件，全程离线。缺少旧日志时去掉 --legacy 和后面的路径，仅复查 T15。若找不到原目录，按第 13 页复跑，将 src 改为新目录。

```bash
src=outputs/closed_loop/20261221T113249_066791Z_6593351e4159
out=$(.venv/bin/python -m experiments.review "$src" --legacy ../doosan_vf_admittance)
echo "$out"
cat "$out/depth_counts.csv"
cat "$out/summary.json"
```

| 假设终深下限 | 关闭导纳达标数 | 开启导纳达标数 |
| --- | --- | --- |
| 4.90 mm | 32 | 32 |
| 4.95 mm | 0 | 32 |
| 4.98 mm | 0 | 32 |
| 5.00 mm | 0 | 0 |

这些数字仅检验深度判据的敏感性。正式合格率还需预先明确有效孔腔、独立深度测量、保持时间、卡滞、载荷违规、滑移和超时条件。不能根据本表挑选阈值。

### 查看历史数据（仅带 --legacy 时生成）

```bash
cat "$out/baseline.csv"
cat "$out/hardware_log_audit.csv"
xdg-open "$out/figures/tracking.png"
```

在 outputs/review 本次目录中，feedback.csv 记录每组控制周期平均横向力的峰值，范围 10.55 至 23.80 mN。baseline.csv 记录旧传感器系 40 帧空载数据，三轴力样本标准差约为 5.06、3.89、6.30 mN。不同坐标系、带宽和工况下不能直接推算动态可分辨性。

跟踪图左右分别对应 153058、154440。由上到下看距起点位移、位置误差、主机采样差与反馈更新间隔、控制输入力矩。阴影表示保持。第一份缺反馈序号与控制器目标。第二份更新间隔中位数约 100 ms。停止文件与末行分开读，空白字段表示缺失。

缺少文件或摘要不符时，核对源目录及 manifest.json，勿改写原始记录。旧日志仅用于排查，停止根因和动态测量能力仍待核验。

## 路线 B　从 T20 接续到 T21

在项目根目录执行。工作台按 F1，从目录选择本页。路线 B 的原文与执行记录都保存在 docs 下。下列命令只读文件，不启动仿真、训练或设备连接。

```bash
.venv/bin/python docs/check_route.py
less docs/route_b_execution.md
less docs/implementation_plan_route_b.md
```

按 q 退出 less。首次采用路线 B 时应显示原编号已完成 20/53，字母子项已完成 0/12。检查器读取 docs/tasks.csv 和 V5 章节，结果只在终端显示。若报错，按编号查重复、缺项、前置循环或缺少的证据路径。

### 研究方向与检查节点

| 阶段 | 工作重点 | 继续条件 |
| --- | --- | --- |
| T21、T21a/b | 六表、分组、三任务接口 | 拟合与校准来源独立 |
| T22～T30a | 辨识、校准、动作与计分 | 同一允许集并保留强对照 |
| T31～T32b | 独立复测和姿态诊断 | 书面决定继续、补证或转向 |
| T32c/d、T39 基础 | 曲面和异形件原型 | 重做时序、回放和物理检查 |
| T33～T38b | 条件训练、共享与负迁移 | 三任务通过检查才联合训练 |
| T39～T42 | 完整回合、先导和留出 | 冻结后才能开最终留出 |
| T43～T53 | 现场条件、独立测量与统计 | 按工装核验，先导单列 |

圆销看有效孔腔内插深、终深与保持。曲面看首次合格覆盖弧长，往返不重复计算。异形件看有序进入与稳定就位，释放后稳定性另验。三任务分别报告结果和最差任务。

### 下一项的范围

T21 已完成小样例验证，命令见第 21 页。第 22 页的 T21a 统一任务描述、观测、候选、筛选、排序、执行与评价的接口。T21b 核对局部坐标、动作尺度和自由度掩码。T22 用新清单分开拟合和校准。

T32 评审记录见 docs/decision_t32.md。V5.2 优先核对 B1 与 B2 的几何误差传播。腕矩增量待证，排序训练暂停。T43 追溯与 T44 设计见第 50、51 页。跟踪停止根因和实机可辨性仍未知。

## T21　三任务数据契约与分组检查

在 Linux 项目根目录运行。工作台按 F1 从目录选择本页。先用默认小清单复核，再考虑增量登记。命令只读原始归档，每次在 outputs/split 下建立新目录。

```bash
out=$(.venv/bin/python -m experiments.split --config configs/split_v1.json)
echo "$out"
.venv/bin/python -m experiments.validate_data --run "$out"
cat "$out/group_report.csv"
cat "$out/conflicts.csv"
```

### 默认结果与追溯

应看到 valid 为 true，三条样本、三个 debug 组，跨用途共享实体数为零。插销取自仿真，曲面和异形件是手写测试样例。开发组为零，peg_fit_cal_available 为 false，仅适用于原始排错清单。快照、候选、分支和策略决策表只有表头。

| 文件 | 查看内容 |
| --- | --- |
| split.json | 用途、组号、实体、输入摘要和冻结时刻 |
| group_report.csv | 每任务各用途组数及回合数，missing 表示待补 |
| episodes.csv | 来源、父轨迹、工装与原始行号 |
| samples.csv | 帧序号和时间、值、策略可见字段 |
| sources.json | 原档摘要、时效与历史长度 |
| validation.json | 校验结果、隔离清单、缺失用途 |

插销第 2120 步对应源观测文件第 54 行。视觉 25 号，腕力 521 至 528 号，位姿 264 号。最新帧龄为 60、4、4 ms，腕力历史跨度 14 ms。详细字段见 docs/data_contract.md。

### 反例与故障排查

```bash
.venv/bin/python -m unittest discover -s tests -p test_split.py -v
.venv/bin/python -m unittest discover -s tests -p test_data_contract.py -v
```

输入摘要不符时核对原运行目录，不能用手写值补齐。用途冲突时查看终端打印的失败目录，在 conflicts.csv 沿 chain 查共享实体。缺关键编号会隔离关联组。修正清单副本后重新运行，保留原记录。追加时在副本填 previous_run 为上次成功目录，保留全部原行。

## T21a　三任务决策接口

从项目根目录运行。工作台按 F1，从目录选择本页。演示使用第 21 页的插销仿真片段及两条手写样例。全程离线，只输出参考值，不启动控制器或连接设备。

```bash
out=$(.venv/bin/python -m experiments.task_interfaces)
echo "$out"
cat "$out/summary.json"
cat "$out/offline_fixtures.json"
.venv/bin/python -m unittest discover -s tests -p test_task_interfaces.py -v
```

### 如何读结果

每次在 outputs/task_interfaces 下创建独立目录。先看 summary.json。默认三条均为 invalid_model，执行次数为零。另用测试替身检查正例，8 个候选中 6 个通过示例步长筛选，三条均选择 advance。替身只检查接口，不能用于放行动作。

| 接口 | 在 examples.json 或独立评价文件中核对 |
| --- | --- |
| describe | task 中的局部目标、推进轴、接触带、尺度和掩码 |
| observe | observation 中的估计、腕力历史、反馈与帧龄 |
| propose | checks 中各 action 的编号和六维增量 |
| screen | allowed、margin_m 和 reason。默认退出见 default_exit |
| rank | scores 仅含允许项。特征顺序见顶层 features |
| execute | execution 含四步参考序列及 dry_run 状态 |
| evaluate | offline_fixtures.json 中的独立手写轨迹及结果 |

### 排查方法

- 观测过期时检查三路到达时间。坐标或参考点不符时核对第 21 页源记录。禁止直接改名绕过检查。
- step_limit 表示示例步长超限。not_allowed 表示选中编号未通过筛选。两者都不能用排序分数覆盖。
- 人工评价样例中，达标与过载同时发生时 completed 必须为 false。不可用这两条轨迹给三条观测补标签。

接口白名单及适用范围见 docs/task_interfaces.md。第 23 页的 T21b 核验坐标、换点、动作尺度和掩码。新开发数据见第 24 页。

## T21b　局部动作、坐标与换点

从 Linux 项目根目录执行。工作台按 F1 后在目录选本页。程序读取第 22 页三条排错样例，检查全部候选，包含被拒项。曲面和槽位使用示例世界坐标，无实际动作。

```bash
out=$(.venv/bin/python -m experiments.local_actions)
echo "$out"
cat "$out/summary.json"
cat "$out/probes.json"
.venv/bin/python -m unittest discover -s tests -p test_local_actions.py -v
```

### 读取结果

输出位于 outputs/local_actions 的新目录。summary.json 应有三类任务、八个候选、四个预期拒绝。平移还原误差 max_error_m 应不超过 1e-12 m。

| 文件与字段 | 核查方法 |
| --- | --- |
| actions.json 的 axes_world | 三列分别为局部 X、Y、Z 轴在世界中的方向 |
| description | 查 scale_m、scale_rad、dof_mask 和腕力参考点 |
| actions | delta 是局部增量，normalized 是无量纲值，world 是世界增量 |
| recovered、inverse | 分别从尺度和世界增量还原，与 delta 逐维比较 |
| probes.json 的 local_moments_nm | 世界 +X 力臂 10 mm，沿 Y 施加 ±2 N，插销局部 Z 力矩应为 ∓0.02 N·m |
| half_turn_rad | 半圈偏差，D 形件为 π，二重对称示例为零 |

### 异常时先检查

- normal_flip、zero_tangent 和 jump 分别检查法向符号、路径切向及相邻帧转角。示例跳变阈值为 30°。禁止用上一帧强行覆盖异常。
- rotation 表示 V1 屏蔽的转动非零。三平移掩码为 111000，转动只做数学测试。力矩换点前先统一坐标，再确认旧点减新点的顺序。
- 反例只在预期拒绝时通过。若运行失败，查看失败目录的 error.txt。字段表见 docs/local_actions.md。

第 24 页另行核查独立拟合和校准来源。上述样例全部用于排错。

## T22　插销轨迹采集与覆盖检查

Linux 项目根目录执行，工作台按 F1 选择本页。第一段只检查来源，第二段运行 MuJoCo 三平移仿真。每次在 outputs/peg_pilot 下生成新目录。无需连接设备。

```bash
plan=$(.venv/bin/python -m experiments.peg_pilot --plan-only)
cat "$plan/validation.json"
.venv/bin/python -m unittest discover -s tests -p test_peg_pilot.py -v
```

默认预检应为 102 组，valid 为 true。正式采集入口也会先冻结用途，发生冲突时停止。整轮约占 38 MB。

```bash
out=$(.venv/bin/python -m experiments.peg_pilot)
echo "$out"
cmp "$plan/plan.json" "$out/plan.json"
cat "$out/summary.json"
head -n 2 "$out/trajectory_manifest.csv"
grep missing "$out/coverage.csv" | head
```

### 查看结果

| 文件 | 核查方法 |
| --- | --- |
| split.json、group_report.csv | 拟合 60、校准 21、验证 21。重复运行不可重复计数 |
| trajectory_manifest.csv | 每条一行。planned_stage 是设计阶段，modes 来自到达观测 |
| coverage.csv | 按模式、用途和因素列独立组数。missing 包括未覆盖和不适用项 |
| horizons.csv、peaks.csv | 五个时点共 510 行。另查每条轨迹逐步峰值及步号 |
| 回合子目录 | visible.json 供在线输入，trace.npy 与原始消息供离线审计 |

本版 102 条有效。一条同时属于接近和孔口，不能把模式数相加。22 条沿卸载方向，21 条终步合力下降。无模型拟合或正式测试。

### 遇到异常

预检失败查 conflicts.csv。初态穿透或观测无效时查 status.json，不补写标签。更改配置后重新核对分组和覆盖。详见 docs/peg_pilot.md。

## T23　分模式载荷辨识

在 Linux 项目根目录执行。工作台按 F1 选择本页。默认读取 configs/load_model.json 固定的 T22 归档，不必重新采集。全程离线，无设备动作。

```bash
out=$(.venv/bin/python -m experiments.identify)
echo "$out"
cat "$out/rank_report.csv"
cat "$out/summary.json"
.venv/bin/python -m unittest discover -s tests -p test_load_model.py -v
```

### 查看结果

在 outputs/identify 对应目录查表。拟合 60 个家族，冻结模型后验证 21 个家族。五个时点共 105 条验证记录。六个设计矩阵均为 13 列满秩，条件数约 7.9～71.0。

| 文件 | 查看内容 |
| --- | --- |
| model.json | 版本、拟合组、标准化参数、分模式和时点的系数 |
| rank_report.csv | 力与力矩各自的有效秩、条件数和动作计数 |
| metrics.csv | 各时点模型与沿用腕力均值的误差、各轴动作预测差 |
| directions.csv | 各方向的误差。每个方向仅一个验证家族 |
| residuals.csv | 六通道真值、名义预测与残差，单位 N 和 N·m |
| figures 目录 | force.png、moment.png 分别用 mN 和 µN·m 绘图 |

### 判断与排查

- summary.json 中 rmse 越小越好。hold_rmse 为基线。孔口模型优于基线，孔内两项都较差。接近验证样例的真实载荷均为零。
- steps_above_rmse 按三轴、五时点统计 0.1 mm 动作相对零动作的预测差超过误差的次数。该数值不能证明动作可安全执行。
- 摘要不符时先核对输入归档。秩不足时查重复组和缺失方向。过期或不完整历史须先复核第 17 页时序检查。

本版 calibrated 为 false。此版暂停校准，后续见第 26 至 29 页。适用域和失效案例见 docs/load_model.md。

## T23a　物理尺度与动作可分辨性

从 Linux 项目根目录执行，工作台按 F1 选择本页。只做离线诊断，读取 T22 拟合来源、T23 冻结参数及可用的历史记录。四组仿真参数均不得直接用于设备。

```bash
a=$(.venv/bin/python -m experiments.scale_audit)
b=$(.venv/bin/python -m experiments.scale_audit --reverse)
c=$(.venv/bin/python -m experiments.scale_check "$a" "$b")
echo "$a" "$b" "$c"
cat "$a/summary.json"
cat "$c/grid_rms.csv"
.venv/bin/python -m unittest discover -s tests -p test_scale_audit.py -v
```

### 读数和文件

前两次在 outputs/scale_audit 下分别生成正序、反序结果。每次 12 个父轨迹、96 个快照、1824 个分支。第三次在 outputs/scale_check 下核对两次归档，并用 0.125 ms 复查。全部重跑需数分钟。

| 文件 | 重点 |
| --- | --- |
| scales.csv、paired.csv | 分组中位数与配对明细，实际位移相对同初态零动作 |
| prediction.csv | 原参数下的动作载荷差与 T23 预测差的误差 |
| hardware_log_audit.csv | 旧停止日志。legacy 缺失时只报告仿真 |
| grid_rms.csv、refined.csv | 对照 0.5、0.25 ms 和选定案例的更细步长 |
| windows.csv | 原参数下五个时点的单点与前 20 ms 均值比较 |
| ordering.csv | 加噪后动作与零动作的合力大小关系保留率 |

### 异常与限制

位置指令 0.1 mm 时，原参数孔内终点力差的步长敏感性超过动作效应。查 end_diff_n 和 end_effect_n，再看 mean_diff_n。均值不能替代逐步峰值。

若出现摘要不符或分支顺序影响结果，保留失败目录并核查源版本。静态读数档差不能推定实机带宽或动态分辨率。此阶段暂停校准，后续见第 29 页。完整结论见 docs/scale_audit.md。

## T22a　插销扩展采集与双标签

从 Linux 项目根目录运行，工作台按 F1 选择本页。仅用 MuJoCo 离线运行。第一段预检及复核现有归档，第二段重新采集，约需数分钟和 700 MB 空间。

```bash
plan=$(.venv/bin/python -m experiments.peg_dual --plan-only)
cat "$plan/validation.json"
src=outputs/peg_dual/20261222T022728_358746Z_160ee1353a85
check=$(.venv/bin/python -m experiments.dual_check "$src")
cat "$check/summary.json"
.venv/bin/python -m unittest discover -s tests -p test_peg_dual.py -v
```

```bash
out=$(.venv/bin/python -m experiments.peg_dual)
echo "$out"
cmp "$plan/plan.json" "$out/plan.json"
cat "$out/summary.json"
```

复查新采集时，将第一段 src 改为新目录。采集中断可在 peg_dual 命令后加 --resume 和中断目录，写入新目录。预检发现与旧版实体或种子重叠时查 overlap.csv，用途冲突查 conflicts.csv。

### 查看结果

189 个独立家族分为 84 个拟合、63 个校准、42 个验证。每个家族在四套动力学和两个步长下复用。不得把 1512 条轨迹当作 1512 个独立样本。

| 文件 | 查看内容 |
| --- | --- |
| trajectory_manifest.csv | 用途、组号、实际模式、步长、求解与接触切换 |
| targets.csv | 每条有效轨迹五个时点，含单点、均值、峰值、冲量及零动作对照 |
| coverage.csv | 各参数、模式和用途的独立家族数与空区间 |
| dual_check 下的 grid_rms.csv | 仅用拟合组比较步长，ms 为 0 表示合并五时点 |

20 ms 均值计入右端点，欧拉冲量计入左端点。均值不能替代峰值。摘要不符、时序或回放错误时先查失败目录 error.txt。字段与适用范围见 docs/peg_dual.md。扩展辨识见第 28 页。

## T23b　双标签扩展辨识与验证

在 Linux 项目根目录执行，工作台按 F1 选择本页。读取第 27 页的固定归档，先用 84 个家族拟合，冻结全部参数后使用 42 个家族验证。63 个校准家族保留。无需重新采集。

```bash
out=$(.venv/bin/python -m experiments.identify_dual)
echo "$out"
cat "$out/summary.json"
head -n 7 "$out/rank_report.csv"
grep '^base_250,mean,inside,' "$out/overall.csv"
.venv/bin/python -m unittest discover -s tests -p test_identify_dual.py -v
```

### 查看输出

outputs/identify_dual 下的 16 个模型文件对应四种动力学、两种步长和两种目标。250、500 表示微秒。point 为单点，mean 为 20 ms 均值。力用 N，力矩用 N·m。

| 文件 | 核查内容 |
| --- | --- |
| models 目录、frozen.json | SI 系数和版本摘要。calibrated 为 false |
| rank_report.csv | 每个模式的力与矩分开记录有效秩、条件数和动作计数 |
| overall.csv、ms.csv | 总体与各时点误差 err，保持当前腕力均值的误差 hold |
| action.csv、families.csv | 按动作和家族查误差、峰值缺口和变化方向 |
| residuals.csv | 逐条残差，按用途分组后的验证记录 |
| figures 目录 | horizon.png 比较保持基线，direction.png 比较动作效应 |

### 避免误读

- 图中红色表示误差比大于 1。孔内前 40 ms 和轴向动作的力矩应单独复查。均值预测不能替代实际峰值。
- stiff 接近阶段载荷全零，设计秩为 12/13。unidentified_zero_control 只供空载对照。非零目标秩不足时检查初态和方向，禁止把重复窗口当独立来源。
- 摘要不符先核对 T22a 来源。不要修改旧归档或用校准样本调整模型。适用范围及 T24 决定见 docs/identify_dual.md。

## T24　独立家族残差校准

### 在项目根目录复现

先确认 T22、T22a 和 T23b 原始归档仍在。Linux 终端按顺序执行，保留同一个窗口。第一行会用六个进程重建诊断组。固定种子重跑只用于核对结果，家族数不会增加。

```bash
data=$(.venv/bin/python -m experiments.calibration_data)
out=$(.venv/bin/python -m experiments.calibrate "$data")
echo "$data" "$out"
cat "$out/summary.json"
head -n 4 "$out/coverage_by_mode.csv"
.venv/bin/python -m unittest discover -s tests -p test_calibrate.py -v
```

### 查结果

outputs/calibration_data/ 下保存诊断计划、分组和 210 条轨迹。两个步长共用 105 个家族。outputs/calibrate/ 下的 summary.json 应显示 63 个校准家族、105 个诊断家族和 action_release 为 false。摘要或来源校验失败时查运行目录的 error.txt，保持原归档不变。

calibration.json 存各模式半径，scores.csv 存家族残差。打开 coverage_by_mode.csv，筛选 base_250_mean.json 和 residual。joint_hits 统计五个时点力与力矩都覆盖的家族数，peak_joint_hits 统计所有区间都没漏峰的家族数。

### 读数与限制

孔口五点联合覆盖 28/35，逐步峰值通过 34/35。孔内分别为 30/35 和 17/35。两项判据不同，孔内有 14 个五点通过的家族仍然漏峰。在 missed_peaks.csv 查 peg_diagnostic_v1_071 的 -x 动作，98.5 ms 的力矩峰值超过残差上界约 342 µN·m。

diagnostics.csv 保留逐项结果。力用 N，力矩用 N·m。几何与残差相加会扩大包络。仅作仿真诊断，禁止用于动作放行或实机外推。详见 docs/calibration.md。

## T25　误差盒、方向锥与容限下界

### 从项目根目录复现

在 Linux 终端执行。工作台按 F1 后从目录选择本页。沿用第 29 页的归档，只读决策前观测和冻结参数，无需重新采集。每次在 outputs/envelope 下新建目录。

```bash
out=$(.venv/bin/python -m experiments.envelope)
echo "$out"
cat "$out/summary.json"
grep 'peg_diagnostic_v1_071,' "$out/candidates.csv"
.venv/bin/python -m unittest discover -s tests -p test_envelope.py -v
```

### 读数和定位

summary.json 应有 105 个家族、735 个候选、3675 条预测行。candidates.csv 每行一个候选，passed_at_one 是直接验算倍率 1 的结果。按示例限值，孔口通过 245/245，孔内通过 183/245。接近仅作空载对照。

| status | 含义 | 查看字段 |
| --- | --- | --- |
| nominal_failure | 倍率 0 已超限，保留残差 | lower 与 upper 留空 |
| finite | 二分区间宽度至多 0.000001 | lower 通过，upper 失败 |
| capped | 到上限 4 仍通过 | lower 为 4，upper 留空 |
| invalid | 输入或计算无效 | 接口返回原因，批处理查 error.txt |

查 071 家族的 -x，首次超限在 60 ms。用相同 episode_id、action 和 mode 在 bounds.csv 查该时点。弯矩上界约 0.002044 N·m，超过示例值 0.002 N·m。余量为负表示超限。力用 N，力矩用 N·m。

### 参数和限制

configs/envelope_v1.json 只给离线示例限值。位置半宽与方向半角随倍率扩大，固定角为零。模型、模式和残差不变。摘要不符时核对原始归档，缺行或非有限数值不能按通过处理。

action_release 始终为 false。T24 存在欠覆盖与漏峰，五段均值无法保证逐步峰值。计算方法、适用范围与诊断结果见 docs/envelope.md。

## T25a　解析包络与适用条件复核

### 在项目根目录运行

工作台按 F1，在目录选择本页。使用原 T24、T25 归档，不需要重新采集。命令按顺序执行，每次在 outputs/envelope_check 下建立新目录。

```bash
out=$(.venv/bin/python -m experiments.envelope_check)
echo "$out"
cat "$out/summary.json"
cat "$out/limit_cases.csv"
cat "$out/counterexamples.csv"
.venv/bin/python -m unittest discover -s tests -p 'test_envelope*.py' -v
.venv/bin/python docs/check_route.py
```

### 核对结果

summary.json 应有 120 行约束、8412660 次位置和方向组合计算，violations 为 0。重复时点和网格点均不增加独立家族数。action_release 必须为 false。

| 文件 | 读法 |
| --- | --- |
| analytic_vs_sampled.csv | 比较 min_slack 和负的 tolerance，按单位分开看 |
| limit_cases.csv | 七个边界例的 ok 应全为 True |
| counterexamples.csv | 四个假设外示例与 071 回归，ok 表示复现预期现象 |

旧例步长 0.5，插入下界约 0.895303，沿面约 1.109729。两者均无量纲。071 的 60 ms 是弯矩包络首次越过示例限值，98.5 ms 是实际仿真力矩范数峰值。两项检查独立。

### 失败排查与下一步

configs/envelope_check.json 固定了源码摘要、网格和数值容差。摘要不符先查版本。发现越界时保留失败目录，按 case、ms、error_m 和 direction 复核，禁止事后放宽容差。详细复盘见 docs/reviews/20261222_R1_v1.md。

采样未发现越界仅支持当前数学实现。峰值校准、动作差与组合动作适用域仍待补证，不放行动作，不启动训练。

## T25c　插销组合动作适用域

### 从项目根目录复现

工作台按 F1 从目录选择本页。第一段检查旧归档、冻结新分组和菜单，无需仿真。每次在 outputs/action_domain 下建立新目录。保持同一终端。

```bash
plan=$(.venv/bin/python -m experiments.action_domain --plan-only)
cat "$plan/group_report.csv"
.venv/bin/python -m unittest discover -s tests -p test_action_domain.py -v
```

第二段用六个进程运行 MuJoCo 验证分支。固定种子复跑不增加独立家族数。

```bash
out=$(.venv/bin/python -m experiments.action_domain)
echo "$out"
cmp "$plan/split.json" "$out/split.json"
cat "$out/summary.json"
grep 'advance_2_zero,advance_2_zero,inside,' "$out/action_domain.csv"
```

### 应看到什么

cmp 无输出表示分组和菜单一致。154 个预留家族中只运行 28 个验证家族，每家族 16 条分支，共 448 条。拟合、校准、诊断各 42 个家族仍保留。十一候选中只有推进和回退各 0.1 mm 两项匹配原单轴动作。

| 产物 | 检查内容 |
| --- | --- |
| action_domain.csv | 按模式查原支持数、拒绝原因、验证误差和位移 |
| branches.csv | 查分支卸载方向、接触切换和末端模式 |
| validation.csv | 查每家族相对保持的效应与预测误差 |

### 排错与限制

配置为 configs/action_domain.json。分组重叠时停止，保留失败目录。摘要不符先核对原始归档。仅预检的新验证误差为空。位移用 m，力用 N，力矩用 N·m。

孔内推进 0.2 mm 的力矩差误差约 129 µN·m，实际差约 40 µN·m。域外动作仅作仿真诊断，in_domain 仅记录原模型支持范围，action_release 始终为 false。详见 docs/action_domain.md。

## T24a　分段均值与物理步峰值校准

### 快速复核已有诊断

在项目根目录运行，工作台按 F1 从目录选择本页。以下命令只读取原始轨迹，每次在 outputs/peak_audit 下新建目录。

```bash
diag=outputs/peak_diagnostic/20261222T064155_816791Z_bf8cba7b082e
out=$(.venv/bin/python -m experiments.peak_audit "$diag")
echo "$out"
grep 'all16,full,joint' "$out/peak_coverage.csv"
grep 'inside,.*all16' "$out/screen.csv"
.venv/bin/python -m unittest discover -s tests -p test_peak.py -v
```

### 从头复现

保留 T25c 的冻结清单。以下四步按顺序在同一终端运行，采集各用六个进程。固定种子复跑不增加独立样本。每步创建同名输出子目录。

```bash
data=$(.venv/bin/python -m experiments.peak_data)
cal=$(.venv/bin/python -m experiments.peak_calibrate "$data")
diag=$(.venv/bin/python -m experiments.peak_diagnostic "$cal")
out=$(.venv/bin/python -m experiments.peak_audit "$diag")
echo "$data" "$cal" "$diag" "$out"
cat "$out/summary.json"
```

### 判读与排错

M0 为原均值包络，M1 增加独立校准的峰值余量。每模式 21 个诊断家族，每家族 16 个动作。六项约束全部覆盖的家族数，孔口从 1 增至 19，孔内从 0 增至 13。

孔内按示例限值误放从 3/264 降到 0/221，误拒从 46/307 增至 86/307。peaks.csv 中下界已反号，excess 大于零表示漏界。力用 N，力矩用 N·m。查 decisions.csv 可区分漏界和示例超限。

若校准摘要不符，查 error.txt 和 configs/peak_v1.json，保留失败目录。禁止跳过校验。action_release 始终为 false。协议与结果见 docs/peak_protocol.md 和 docs/peak_audit.md。

## T24b　几何误差与残差分解

### 从项目根目录复核

工作台按 F1 选择本页。程序读取第 33 页冻结的诊断归档，不重新采集、拟合或校准。每次在 outputs/error_budget 下建立新目录。

```bash
out=$(.venv/bin/python -m experiments.error_budget)
echo "$out"
cat "$out/summary.json"
grep 'inside,.*all16' "$out/error_budget.csv"
head -n 4 "$out/changes.csv"
.venv/bin/python -m unittest discover -s tests -p test_error_budget.py -v
```

### 读数与排查

42 个家族、672 条仿真分支。box_hits 和 cone_hits 均为 42。每模式 21 个家族，每个家族的 16 项动作和五段均值需一起检查。全宽按直径计算，力用 N，力矩用 N·m。

| 文件 | 查看内容 |
| --- | --- |
| geometry.csv | 真实位置偏差与方向误差是否落在视觉范围内 |
| energy.csv | 名义残差、条件残差、几何项及交叉项 |
| error_budget.csv | 五种方法的覆盖、全宽、误放、误拒与空集 |
| family_budget.csv | 单个家族的覆盖和深度代价 |
| decisions.csv、changes.csv | 逐动作结果与两种相加方案的判定变化 |

孔内看 all16。几何加名义残差和几何加条件残差的均值联合覆盖均为 21/21，方向峰值联合覆盖分别为 12/21 和 13/21。误拒从 101/307 增至 121/307。两者均未加入第 33 页的峰值余量。

若出现摘要不符，请核对 configs/error_budget.json 和原诊断目录。若位置误差复算失败，检查决策时点、销尖换点和单位。不得将真实偏差传给策略。action_release 保持 false，详见 docs/error_budget.md。

## T25b　同状态动作差校准

### 从项目根目录复算

使用已有的 T24a 诊断轨迹和冻结半径。每次生成一个新目录，不训练、不执行动作。首行成功后再读结果。

```bash
out=$(.venv/bin/python -m experiments.pair_resolution)
echo "$out"
cat "$out/summary.json"
grep 'all55' "$out/by_mode.csv"
grep 'wrong' "$out/pair_resolution.csv"
.venv/bin/python -m unittest discover -s tests -p test_pair_resolution.py -v
```

### 如何读表

outputs/pair_resolution/ 下每次运行含 42 个家族，每家族 11 个动作、55 对。逐对表的 predicted_nm 和 actual_nm 为动作 A 减 B 的弯矩峰值差，单位 N·m。预测差为正且超过半径和平局容差之和时，判断 B 的弯矩更小。区间碰到平局带则未判。

| 模式与方法 | 家族全覆盖 | 判定数 / 总数 | 错序 | 未判 |
| --- | --- | --- | --- | --- |
| 孔口配对差界 | 19/21 | 230/1155 | 0 | 925 |
| 孔口绝对界之和 | 21/21 | 38/1155 | 0 | 1117 |
| 孔内配对差界 | 18/21 | 88/1155 | 2 | 1067 |
| 孔内绝对界之和 | 21/21 | 0/1155 | 无判定 | 1155 |

### 核对与限制

在 by_family.csv 查 g_eb10a85c8044b07f，两次错序来自同一次回退与两个负 X 纠偏动作的比较。figures/calibration.png 中横线以下含边界为覆盖，竖虚线右侧才判断方向。红叉标记错序。

by_mode.csv 的 supported1 只看原域内推进与回退，42 对全部未判。独立扰动复测次数为零，反转率留空至 T32a。保持动作放行关闭。若摘要校验失败，检查 configs/pair_resolution.json 对应的原始归档，勿替换冻结半径。详见 docs/reviews/20261222_R2_v1.md。

## T26　候选动作生成与离线筛选

### 从项目根目录复算

复用 T24a 诊断归档的已到消息和冻结模型。命令会新建 outputs/candidates/ 下的运行目录，不下发动作。若首行报错，先核对 configs/candidates.json 指向的归档和摘要。

```bash
out=$(.venv/bin/python -m experiments.candidates)
echo "$out"
cat "$out/summary.json"
grep ',empty,' "$out/states.csv"
grep 'bending_max_nm' "$out/candidates.csv" | head -3
.venv/bin/python -m unittest discover -s tests -p test_candidates.py -v
```

### 查看允许集与拒绝明细

| 文件 | 核对内容 |
| --- | --- |
| states.csv | 每状态候选数、通过数、退出或选择结果 |
| candidates.csv | 每项六维增量、允许位、拒绝原因、六通道最小余量 |
| timing.csv | 各状态生成、筛选和含示例选择的总耗时，单位 µs |

插销 42 个状态各 11 项。组合动作拒绝 336 项，超出已辨识步幅拒绝 42 项。其余 84 项中，16 项因弯矩上界拒绝，68 项通过。孔口 21 个状态和孔内 13 个状态各留两项，孔内 8 个状态为空集。

### 如何解释退出和选择

empty 退出，single 直接取唯一项，ranked 只在通过项中比较，平分取编号字典序最小者。示例分数为沿推进轴的位移。域外项跳过载荷计算，空白余量表示未计算。负余量表示违反示例限值。

曲面 12 项、就位 6 项使用独立开发尺度，均因缺少模型退出。V1 姿态增量为零。局部参考位置范围仅作仿真检查。保持 action_release=false。详见 docs/candidates.md。

## T27　B1、B2 与几何基线 G

### 从项目根目录复算

用冻结的 T26 菜单和 configs/baselines.json 评分。先保存决策，再读取 T24a 的实际合格位做离线核对。每次在 outputs/baselines/ 新建运行目录。

```bash
out=$(.venv/bin/python -m experiments.baselines)
echo "$out"
cat "$out/summary.json"
grep ',True,True,False' "$out/states.csv" | head -2
.venv/bin/python -m unittest discover -s tests -p test_baselines.py -v
```

### 查看对照

| 方法 | 筛选和排序 | 两项 / 空集 | 域内误拒 |
| --- | --- | --- | --- |
| B1 | 不传播几何误差，评分同 B2 | 42 / 0 | 0/84 |
| B2 | T26 筛选，综合推进、余量和横移 | 34 / 8 | 16/84 |
| G | 复用 B2 允许集，先推进再对中 | 34 / 8 | 16/84 |

states.csv 每行对比同一状态的允许集与选择。末三列依次标记 B1 与 B2 的集合差异、选择差异，以及 B2 与 G 的排序差异。上面的 grep 显示前两条因空集而改变选择的记录。

scores.csv 含拒绝原因和评分分量。G 按推进降序、几何残差升序排列，综合分留空。平分按动作编号升序。audit.csv 只核对域内动作的实际合格位。空集退出，单项直选，均不评分。

### 限制与排查

孔内 8 个空集解释全部选择变化。另 34 个状态只能比较推进与回退，无法检验纠偏收益。曲面与就位无模型退出。保持 action_release=false。摘要不匹配时核对原始归档和菜单版本，不替换冻结参数。详见 docs/baselines.md。

## T28　常规法、短时前瞻与超时回退

### 从项目根目录复算

使用 T26 的已到消息和 T27 冻结评分，输出到 outputs/lookahead/ 下的新目录。仅读取归档并计算参考增量和选择，不执行动作。

```bash
out=$(.venv/bin/python -m experiments.lookahead)
echo "$out"
cat "$out/summary.json"
grep ',empty,' "$out/rollouts.csv" | head -2
.venv/bin/python -m unittest discover -s tests -p test_lookahead.py -v
```

### 核对运行结果

| 文件 | 读数和用途 |
| --- | --- |
| decisions.csv | G、B2、lookahead 的共有允许集、选择、状态和耗时 |
| rollouts.csv | 每种首动作的预测续行、分数和阶段，空集扣分 |
| b0.csv | 常规法单步参考增量，单位 m，单独用于整系统对照 |

插销 42 个状态中，主运行 34 个双项、8 个空集，前瞻与 B2 选择一致。68 条预测路径中 2 条在回退后下一段为空集。曲面与就位各一条接口样例，缺少预测模型，机制对照退出。

### 计时和回退

每法预算 50 ms，含候选与筛选。逐行耗时为 µs，摘要为 ms。前瞻预测两段各 100 ms。出现 timeout_B2 表示丢弃未按时完成的前瞻，使用已按时算出的 B2。若 B2 也超时则 timeout_exit。系统负载可能改变超时数。

预测第二段假定参考位移完全跟踪，腕力取预测末窗均值。真实续行待 T29。保持 action_release=false。若校验失败，检查 configs/lookahead.json 指定的冻结版本。外部方法与比较条件见 docs/baseline_card.md。

## T29　同状态分支与 B2 续行

### 先复算一个浅接触快照

在项目根目录运行。每次新建 outputs/branch/ 下的目录。试跑使用一个孔口家族，两个允许动作分别跑四组共同扰动和一组复测，共十条仿真分支。最后一条命令运行专项测试。

```bash
out=$(.venv/bin/python -m experiments.branch --pilot)
echo "$out"
cat "$out/summary.json"
.venv/bin/python -m experiments.branch_audit "$out"
.venv/bin/python -m unittest discover -s tests -p test_branch.py -v
```

### 扩展到全部诊断家族

去掉首行的 --pilot，再运行同一组命令。完整运行含 42 个家族，34 个双项、8 个空集，272 条共同扰动分支和 68 条复测分支。只读核对旧归档时，将 out 设为对应运行目录后单独运行 branch_audit。

| 文件 | 核对内容 |
| --- | --- |
| states.csv | 允许集、冻结 B2 和空集分母 |
| branches.csv | 首段、末段、退出原因及相对 B2 的差值 |
| segments.csv | 各段动作、实际载荷峰值、偏载冲量与回退 |
| 每个回合子目录 | 起始与首段末快照、扰动表、轨迹和决策观测 |

首段 100 ms，后续最多三段。每段保留 401 个采样点。时间索引相同的分支共享外力，各自重新接收传感消息。empty 表示无法续行，horizon 表示走满四段。末深差须同时查看两条分支运行时长。

### 限制与排查

摘要不匹配时检查 configs/branch.json 绑定的策略和归档版本。禁止将不同版本合并计分。仅仿真诊断，action_release=false。进度代理和峰值不能代替正式收益标签，详见 docs/branch.md。

## T30　插销进度、收益和事件标签

### 从项目根目录复算

读取 T29 全量归档，写入 outputs/labels/ 下的新目录。不重跑动力学，不训练。若归档摘要或时钟校验失败，检查 configs/labels.json 指定的版本。

```bash
out=$(.venv/bin/python -m experiments.labels)
echo "$out"
cat "$out/summary.json"
grep 'load_violation' "$out/labels.csv"
.venv/bin/python -m unittest discover -s tests -p test_labels.py -v
```

### 查看结果

| 文件 | 读数和用途 |
| --- | --- |
| states.csv | 42 个家族，8 个初始空集无动作标签 |
| labels.csv | 340 条分支的累计进度、失败、代价 C、收益 Y、相对收益 A 和事件 E |
| action_means.csv | 按家族和动作汇总，共同扰动与复测分开 |

p0、p1、ph 分别取分叉前、首段后、终止时的历史最大合格插深比例。current 是终止时的当前比例。先退再进只计超过历史最高点的部分。A 为同一家族同一扰动下本动作的 Y 减 B2 的 Y。

E 为 1 要求全程无异常，且合格完成或首段后新增进度至少 0.1 mm。共同扰动组推进为 99/136，回退为 50/136。本批完成数为零，E 只反映短期推进。

### 核查异常

grep 命中复测的第三段弯矩超限。提前失败按剩余时长补足代价，该例 padding 为 0.25，E 为 0。续行空集计失败，初始空集只保留状态。开发阈值与权重见 docs/labels.md。保持 action_release=false。

## T30a　三任务有效进度与独立终点

### 从项目根目录复算

读取 T29 轨迹与 T30 标签，输出到 outputs/endpoints/ 下的新目录。只读核对既有插销分支，曲面与就位用手写样例。命令不会生成训练数据或下发动作。

```bash
out=$(.venv/bin/python -m experiments.endpoints)
echo "$out"
cat "$out/summary.json"
grep 'outside_or_penetration' "$out/peg.csv" | head -1
cat "$out/examples.json"
.venv/bin/python -m unittest discover -s tests -p test_endpoints.py -v
```

### 查看进度与终点

| 输出 | 核对方法 |
| --- | --- |
| peg.csv | 对照分叉前异常、分支异常、峰值进度、当前进度与保持时间 |
| examples.json | 查看 13 个构造样例，含失触、重复覆盖、错误朝向和释放后滑移 |
| summary.json | 340 条分支来自 34 个有允许动作的家族，初始空集另见 T30 |

插销按实际壁面方向核对。10 条异常记录同属一个分叉前家族，分叉后没有新增几何异常。原 T30 标签未覆盖写入。累计进度和最终完成位均与原表一致，完成数为零。

曲面只累计合格区间并集。重复路径覆盖率仍为 1，失触样例为 0.8。就位样例中 constrained 表示保持夹持并到位，completed 还要求释放后独立保持。

### 限制与排查

若输入校验失败，核对 configs/endpoints.json 和 T30 对应的原始归档。保持 action_release=false。新环境接入后需重验曲面与就位。详见 docs/endpoints.md 和 docs/reviews/20261222_R3_v1.md。

## T31　动作前信息匹配

### 从项目根目录复算

运行 28 个开发家族的重复测量，冻结容差后采集 60 个新诊断快照。每次在 outputs/matching/ 下新建目录。仿真只取决策时刻已到的消息，不运行后续动作分支。

```bash
out=$(.venv/bin/python -m experiments.matching)
echo "$out"
cat "$out/summary.json"
cat "$out/calipers.json"
grep 'history_03' "$out/matched_pairs.csv"
.venv/bin/python -m unittest discover -s tests -p test_matching.py -v
```

### 核对配对和未匹配原因

| 配对 | 匹配数 | 主要未匹配原因 |
| --- | --- | --- |
| 腕力增量 | 5/10 | 估计销尖位置差过大 |
| 视觉增量 | 6/10 | 当前力矩差过大 |
| 历史增量 | 1/10 | 当前力矩差过大，部分还存在力差或趋势同向 |

distances.csv 保留全部 30 对，matched_pairs.csv 保留 12 对，unmatched.csv 保留 18 对。distance 为固定项差值除以各自容差后的最大值，须不超过 1。contrast 为待比较信息的差值倍数，须大于 1。历史配对还要求趋势反向。每个回合的 initial.npz 仅用于诊断快照恢复。

### 验证和限制

events.csv 应先记录设计和容差冻结，再记录 60 个快照复核通过。若出现来源重复或摘要错误，先核查 configs/matching.json 和开发归档。不要根据未来收益放宽容差或替换配对。历史仅一对，不能据此判断学习价值。详见 docs/matching.md。

## T32　筛选混淆与学习空间初评

在项目根目录复核冻结数据。下列命令校验源文件摘要，重算选优、配对与区间，写入新的 outputs/gate_review 目录。无需重新仿真。

```bash
src=outputs/gate/20261222T074750_267636Z_730d3b01e75e
out=$(.venv/bin/python -m experiments.gate_review "$src")
echo "$out"
cat "$out/summary.json"
cat "$out/screen_confusion.csv"
.venv/bin/python -m unittest discover -s tests -p test_gate.py -v
```

### 读数与核对

| 文件 | 本批预期 |
| --- | --- |
| summary.json | 60 个父组，45 个双项、2 个单项、13 个空集，无缺测 |
| screen_confusion.csv | all11 中允许 368/2640，首段超限 5 条，均在孔内 |
| pair_review.csv | 12 对匹配，9 对有两项共有动作，未见排序反转 |
| independent_recheck.csv | 47 个非空状态，三种基线与选优一致，空集差值留空 |

查看 figures 下的 history.png、actions.png 和 gain.png。区间为零来自同动作比较。空集率超过开发上限，不能启动训练。首段峰值查源目录 selection_physical.csv，按 episode_id 查 peg_match_v1_007，20 ms 网格漏掉弯矩超限。

### 完整仿真与限制

另起一批使用 `.venv/bin/python -m experiments.gate`，依赖冻结的 T31 快照和本地配置。输出在 outputs/gate。摘要不符时先核对 configs/gate.json 和源批次，保留原记录。被拒动作仅存首段，禁止作收益标签。编号 4 为初步复测，5 至 8 留给 T32a。详见 docs/decision_t32.md。仅限离线诊断。

## T32a　独立复测与排序决定

项目根目录运行以下命令。仅读取已冻结的三批仿真，校验归档摘要，输出到新的 outputs/recheck_review 目录。无需再抽扰动。

```bash
out=$(.venv/bin/python -m experiments.recheck_review)
echo "$out"
cat "$out/summary.json"
cat "$out/r2_review.csv"
.venv/bin/python -m unittest discover -s tests -p test_recheck.py -v
```

### 怎样读表

| 文件 | 预期与限制 |
| --- | --- |
| independent_recheck.csv | 60 行。47 个非空状态对三种基线均差为零，13 个空集不填零 |
| trial_gaps.csv | 180 次双项比较，177 次首段均合格，其中 12 次退出原因不同 |
| matched_review.csv | 30 个原区组，9 对可比，均未反转 |
| sensitivity.csv | 5 个状态各 6 种设置。查 007 的弯矩和退出变化 |
| r2_review.csv | T25b 旧样本单列，9240 次比较有 757 次弯矩次序反转 |

### 仿真来源和排错

归档入口均使用 `.venv/bin/python -m` 加模块名。experiments.recheck 读取 T32 冻结表，对允许项运行 5 至 8 号外力。experiments.recheck_pairs 仅复测旧家族首段。experiments.recheck_probe 固定 5 号外力逐项改变模型或策略。

三个源目录分别为 outputs/recheck、outputs/recheck_pairs、outputs/recheck_probe。若摘要不符，核对 configs/recheck_review.json 指向的原始批次，勿以重跑结果替换。登记的插销追加额度已用完。

### 决定

首段 5 次超限，续行另有 2 次。没有超过 0.02 的基线增益。详见 docs/decision_t32.md。下一步仅限一次曲面异质诊断，训练与实机放行继续关闭。

## T32c　曲面恒力跟踪最小环境

在项目根目录运行。命令校验开发数据，重建曲面载荷模型和裕量，回放同状态分支并运行闭环对照。每次在 outputs/surface_review 下新建目录，不使用 R4 的独立诊断预算。

```bash
out=$(.venv/bin/python -m experiments.surface_review)
echo "$out"
cat "$out/summary.json"
head -4 "$out/episodes.csv"
.venv/bin/python -m unittest discover -s tests -p test_surface.py -v
```

### 核对结果

| 文件 | 修订版开发批次 |
| --- | --- |
| model.json | 五个时间窗的法向力与腕矩模长模型，七列满秩 |
| states.csv | 12 个验证组，8 组允许五项，4 组允许六项 |
| screen.csv | 72 条首段，64 条通过，8 条误拒 |
| branches.csv | 64 条允许分支，52 条完成，12 条慢速超时 |
| episodes.csv | B0、G、B1、B2、P 和 B0 半步长各 12 回合 |

查看 ph 首次覆盖、rmse_n 法向力误差、loss_fraction 失触占比和 failure。目标 10 mm，接触力 0.30 ± 0.10 N，路径带 ±0.10 mm，250 ms 内首次合格覆盖至少 95%。失触按零反力计，重复经过不累加。

### 数据来源与限制

重新采集开发首段用 `.venv/bin/python -m experiments.surface`，续行前缀用 `.venv/bin/python -m experiments.surface_prefix`。两者独立写入同名输出目录。复核默认读取 configs/surface_review_v2.json 锁定的两批数据，摘要失败先检查原目录和配置。

原始轨迹列、前缀版本及失败案例见 docs/surface.md。复用已查看的验证组只支持开发回归。未训练、未连接设备，独立曲面诊断另行登记。

## R4　曲面独立诊断与训练决定

项目根目录执行下列命令。只读复核唯一批次，另写 outputs/surface_gate_review。无需再次仿真。

```bash
out=$(.venv/bin/python -m experiments.surface_gate_review)
echo "$out"
cat "$out/summary.json"
head -6 "$out/gains.csv"
.venv/bin/python -m unittest discover -s tests -p test_surface_gate.py -v
```

### 怎样查证据

| 文件 | 核对方法 |
| --- | --- |
| independent_recheck.csv | 60 个父组。对照每行初选与复测差值，负数保留 |
| gains.csv | all 为主结果，best 对比当阶段最强解析法，multiple 仅含多项 |
| action_stats.csv | 每动作每阶段四次外力的均值与样本标准差 |
| order.csv | 同一状态的动作对是否换序，与超过收益门槛分开 |
| screen_confusion.csv | selection 检查 1440 条首段，check 仅复测允许项 |

51 组有多个候选，9 组仅一项。先用 0 至 3 号扰动选优，再用 4 至 7 号复测。对照动作和选优动作都由 B2 续行。收益门槛 0.02，空集上限 20%。初选和复测均严格超过四种对照才计入 eligible。

### 批次保护与排错

原始生成器 experiments.surface_gate 只用于首次登记批次。outputs/surface_gate/registered 已存在，保留该标记及所有原始数据。遇到校验失败，核对 configs/surface_gate_review.json 的来源、归档摘要和 events.csv 的冻结顺序。禁止重采或以复测收益重选。书面决定见 docs/decision_t32.md，实机证据另列 T32e。

## T32e　仿真收益与实机可测性

项目根目录运行。只读核对历史日志与归档，写入新的 outputs/measurability 目录。无需启动仿真、训练或设备。

```bash
out=$(.venv/bin/python -m experiments.measurability)
echo "$out"
cat "$out/summary.json"
cat "$out/gains.csv"
head -4 "$out/channels.csv"
.venv/bin/python -m unittest discover -s tests -p test_measurability.py -v
```

### 查表与预期

| 文件 | 用途 |
| --- | --- |
| inventory.csv | 16 份历史材料及摘要，核对 present 与资料用途 |
| static.csv | 40 帧静态读数，恒定轴的最小档差留空 |
| tracking.csv | 5 份自由拖动日志，位置差单位 m，时间单位 s |
| sim_gaps.csv | 仅仿真，先在同一父组内按共同扰动配对，再跨组汇总 |
| channels.csv | 8 个工况各 8 个通道，64 行，匹配实机区组为零 |
| gains.csv、r2_counts.csv | 插销与曲面复测收益、旧弯矩次序复核，分别查阅 |

### 解释与故障排查

历史文件在上级 doosan_vf_admittance 内。缺失时查看 inventory.csv，摘要不符时核对 configs/measurability.json，勿用同名新文件替换原证据。仿真来源清单或数据摘要不符会终止复算。

误报与漏报留空表示无有效分母。静态档差不能估计动态分辨率，日志时间间隔也不能代替指令生效延迟。详见 docs/decision_t32.md。暂停排序训练，实机放行关闭。

## T32b　固定小倾角与力矩增量

项目根目录运行以下命令。只读已归档的 288 条确定性轨迹，核对换点、力臂和配对。输出在 outputs/tilt_review 的新目录。

```bash
out=$(.venv/bin/python -m experiments.tilt_review)
echo "$out"
cat "$out/summary.json"
cat "$out/sensitivity.csv"
.venv/bin/python -m unittest discover -s tests -p test_tilt.py -v
```

### 读数与限制

| 项目 | 预期结果 |
| --- | --- |
| traces 与 matched | 288 条轨迹，288 对侧向力匹配，含零倾角对照 |
| rotation_dof | 0，只有三平移，倾角在建模时固定 |
| delta_arm_m_median | 只看 −2° 对 +2°，两种接触设置均约 0.010 m |
| peak_penetration_m | 20 ms 设置约 134 µm，4 ms 设置约 26.7 µm |

时间常数是接触求解参数。55 µm 仅用于与旧插销仿真容差对照。查看 sensitivity.csv 时按 contact_time_s 分开读，穿透统计在同一设置的三行重复，不能相加。

### 完整仿真与排查

另起物理试验使用 `.venv/bin/python -m experiments.tilt`。输出在 outputs/tilt，loads.csv 查单轨迹，pairs.csv 查配对，NPZ 保存 XML、状态与逐步载荷。归档复算固定使用 configs/tilt_review.json 中的原始批次，摘要不符先核对来源。

详见 docs/reviews/20261222_T32b_v1.md。该试验只比较接触力与力矩，未新增转轴，未评估实机辨识率或重新选优。训练和动作放行关闭。

## T32d　D 形件受约束就位

项目根目录执行，读取两批冻结数据，重算实际几何与终点。输出在 outputs/placement_audit 的新目录。

```bash
out=$(.venv/bin/python -m experiments.placement_audit)
echo "$out"
cat "$out/summary.json"
head -3 "$out/endpoints.csv"
.venv/bin/python -m unittest discover -s tests -p test_placement.py -v
```

![D 形槽与实测入槽深度](assets/t32d.png)

### 读数与限制

55 条允许分支和 72 条闭环记录均通过夹持就位，constrained 为 127。未释放，completed 为 0。反向、架住和保持不足另查 placement_review 批次中的 controls.csv。保持 7 ms 的反例虽已到座，仍未达到 100 ms 要求。

开发采集使用 `.venv/bin/python -m experiments.placement`，拟合与闭环使用 `.venv/bin/python -m experiments.placement_review`。各入口按配置中的摘要读原批次，不自动采用最新输出。核对来源与限制见 docs/reviews/20261222_T32d_v1.md。未开启主动偏航、训练或实机放行。

## T43　两次六维停止记录追溯

在项目根目录执行。只读上级 doosan_vf_admittance 的两份原表、配置、停止文件、说明和源码。每次在 outputs/hardware_log_audit 下新建目录，不需要设备。

```bash
out=$(.venv/bin/python -m experiments.hardware_log_audit)
echo "$out"
cat "$out/summary.json"
cat "$out/hardware_log_audit.csv"
cat "$out/milestones.csv"
.venv/bin/python -m unittest discover -s tests -p test_hardware_log_audit.py -v
```

### 时间线与预期读数

| 产物 | 核对内容 |
| --- | --- |
| inventory.csv | 13 份历史资料摘要，含 T32e 登记的 8 份 |
| timeline_153058.csv | 327 行，末行主机目标与反馈差 14.987 mm |
| timeline_154440.csv | 364 行，序号重复 291 行，保持 143 行 |
| milestones.csv | 第 182、265 行进入保持，225 行恢复 |
| summary.json | 共 691 行，能定位的触发帧 0，两次根因未知 |

row 从 1 开始，不含表头。target 为主机目标，controller 为内部目标，actual 为回调反馈。保持判断比较上一目标和当前反馈，查 prior_host_actual_mm。同行目标差查 host_actual_mm。序号变化的主机间隔中位约 100 ms，不能据此推断底层周期或命令生效延迟。

### 停止记录与排查

停止侧文件没有时间戳。153058 报告超过 15 mm，未见越限行。154440 末段可见 1.980 秒，末行差 2.656 mm，超时报告另记 2.481 mm。缺失量留空。

文件缺失或摘要不符时查 configs/hardware_log_audit.json 和封存的 T32e 来源。查看新批次 error.txt，保留原件。详见 docs/reviews/20261222_T43_v1.md。这里只读复核，不启动历史程序。

## T44　三套工装与独立测量设计

项目根目录执行。前两条只查设计表和图件，第三条检验缺项、单位、分辨率预算与实测栏。无需设备。

```bash
.venv/bin/python docs/fixture_plan.py
cat docs/fixture_measurements.csv
.venv/bin/python -m unittest discover -s tests -p test_fixture_plan.py -v
```

![三套工装与独立计量示意](assets/t44.png)

### 图和表怎样读

蓝色虚线为策略视角，橙色标出独立计量。P 查销尖插深与夹持滑移，S 查实测轮廓、反力和首次覆盖，I 查底面中心、偏航与保持。未验证释放只能记夹持就位。

应显示 3 套工装，15 项设计分辨率，已实测 0 项。每套各 4 项，另有 3 项共用。target_resolution 是拟用量具的读数目标。verified_resolution 留空。时间分辨率不代表同步精度。

### 复核与排查

查 docs/reviews/20261222_T44_v1.md 核对夹持、遮挡、换点、校准和独立复位。表格报错先查任务、通道、单位和目标值。用下方命令从制图代码重新生成 docs/assets/t44.png，会覆盖该图。

```bash
.venv/bin/python docs/fixture_plan.py --draw
```

图为测量示意，尺寸与能力未验收。保持训练和动作放行关闭。

## V5.2　阶段证据与测量卡

从项目根目录执行。只读已固定的 T43 和 T32e 批次，在 outputs/review_v52 下另建目录。无需接入设备，不启动仿真或训练。

```bash
.venv/bin/python docs/check_route.py
out=$(.venv/bin/python -m experiments.review_v52)
echo "$out"
cat "$out/summary.json"
cat "$out/counts.csv"
head -2 "$out/measurement_cards.csv"
.venv/bin/python -m unittest discover -s tests -p test_review_v52.py -v
```

### 核对产物

| 文件 | 预期读数 |
| --- | --- |
| hardware_log_audit.csv | 14 个事件，同一行可有多个事件。停止时间留空 |
| figures 下两张 PNG | 主机目标、内部目标、反馈按主机行时刻绘制 |
| vectors 两表 | 327 和 364 行，差向量按列名从左减右，单位 mm |
| first_per_sequence.csv | 154440 按序号取首行共 73 行，最后为第 360 行 |
| measurement_cards.csv | 8 工况各 8 行，64 项动态可辨性仍未知 |

第 50 页的同名审计表按运行汇总。此处按事件列出。去重后可见峰值由 5.118 降到 5.028 mm，不能用去重记录代替逐行判断。摘要不符先查 configs/review_v52.json，不自动改用新批次。

### 当前决定

阶段评审见 docs/reviews/20261222_V52_v1.md。查 docs/theory_note.md 的闭合量和腕矩手算。mode_audit.csv 与 action_audit.csv 在 docs 下，仅有表头。测量卡另存副本填写，保留未测项。

H1 优先。T39 开发回归见第 53 页，T38c 外部对照及 T40 先导见第 54 页。R4 已封存，训练和动作放行关闭。

## T39　三任务独立回合与计分

项目根目录执行。只复用 T29、T32c 和 T32d 的旧开发工况。每次在 outputs/episode 生成新目录，保留失败。无需设备。

```bash
out=$(.venv/bin/python -m experiments.episode)
echo "$out"
cat "$out/summary.json"
cat "$out/pairs.csv"
head -2 "$out/decisions.csv"
.venv/bin/python -m unittest discover -s tests -p test_episode.py -v
```

### 对账与复核

| 文件 | 本机开发回归 |
| --- | --- |
| episodes.csv | 9 组各跑 B1、B2，18 回合含 2 个前缀异常 |
| decisions.csv | 55 次决定，含 1 次空集。超期不执行 |
| pairs.csv | 26 个共同决策点，4 处集合改变，1 组决定不同 |
| 每回合 JSON | 逐决策可见输入，按 index 从 0 查找 |
| 每回合 NPY 与 NPZ | 原始轨迹与逐步进度、跟随差和载荷 |

B1 保留载荷残差，B2 加入几何误差传播。先看 pairs.csv 中的 first_disagreement，空白为无分歧。210 的第 0 次决定分开，B1 推进后超时，B2 空集。134 在决定前就有几何异常，不能丢弃。

### 读数边界与排查

曲面 6 回合合格。异形件 6 回合仅夹持就位，未验证释放。follow 为每段按当前观测计算的共同跟随，只有首段比较几何筛选。插销从 300 ms 快照开始，最多执行 400 ms。

若决定数不同，先查 timeout 和 exit_reason。50 ms 为本机决定软预算，耗时受负载影响。通信列空白。源摘要异常时核对 configs/episode.json 和 error.txt。详见 docs/reviews/20261222_T39_v1.md。

T39 只验证实现。后续外部对照和先导见第 54 页。训练与动作放行关闭。

## T38c、T40 先导与 T41、T42 审查

### 先查已有结果

```bash
.venv/bin/python docs/check_route.py
.venv/bin/python -m experiments.pilot_report
.venv/bin/python -m experiments.evaluate
cat docs/reviews/20261223_overnight.md
```

原编号 36/53，子项 17/22。报告固定读取 12 月 23 日开发批次。evaluate 只核对配对差和缺项，预期 formal 与 holdout_opened 都为 false。三任务均被阻塞。不要将进程正常退出解释为获准评估。

### 复跑开发小试

```bash
.venv/bin/python -m experiments.spiral_trial
.venv/bin/python -m experiments.physical_pilot
.venv/bin/python -m unittest discover -s tests -p test_physical_pilot.py
```

两条实验命令分别在 outputs/spiral_trial 和 outputs/physical_pilot 下新建目录，终端打印路径。前者查 trial.csv，134 在零动作退出，另两组时域用尽。适配版只验证孔口搜索接口。见 docs/baseline_card.md。

后者查 plan.json、episodes.csv、decisions.csv、pairs.csv。44 组、88 回合、326 次决定，163 个共同点有 11 处集合改变，执行分歧为零。复跑时本机负载可引起决定超期，保留该次日志。按回合编号查同名轨迹和观测。

### 结果边界

P 两法各 20 次到时，窗口不足以完成插入。S 各 12 次完成，I 各 12 次夹持就位，未释放。无超载退出，不能判定风险下降。T41 六项审查见 docs/reviews/20261223_T41_v1.md。T42 正式仿真与外推暂停。训练、动作放行关闭。

## 插销时域、空集与 T45 资料复核

### 只读复核已归档的开发结果

```bash
.venv/bin/python -m experiments.horizon_review
.venv/bin/python -m experiments.horizon_resistance
.venv/bin/python docs/fixture_plan.py
.venv/bin/python docs/check_route.py
```

第一条核对冻结源码和 20 组已有 B2 观测。每行列组号、执行段数、退出、集合变化数、首次建议分歧。括号内依次为从零计的决定序号、B1 和 B2 建议。None 表示无分歧或该方法没有建议。源码校验失败先查归档版本。

第二条输出 30 行阻力分解。excess_n 为预测上界减去仿真示例界，单位 N。without_geometry_n 和 without_peak_n 分别只去一个余量后重新取最大差值。正值仍超界。没有被拒动作的执行结果。

### 复跑 B2 开发轨迹

```bash
OPENBLAS_NUM_THREADS=1 .venv/bin/python -m experiments.peg_horizon
.venv/bin/python -m unittest discover -s tests -p test_peg_horizon.py
```

在 outputs/peg_horizon 新建目录，查 episodes.csv、decisions.csv 及同组轨迹。四进程计时受机器负载影响。上面两条只读分析仍指向归档批次。路径、原始数据与分解表见 docs/reviews/20261223_horizon_v1.md。

原 20 组仅延长 B2 至多 5.2 秒。15 组空集，5 组到时，均未达标。17 组同观测建议出现差异。B1 未独立续行，不能比较效果。正式留出关闭。

### 现场资料

T45 缺项见 docs/reviews/20261223_T45_v1.md。工装表 15 项均为设计值。现场授权未核实，未连接设备。原编号 36/53，子项 17/22。

## V5.3　模型支持与自由推进

### 先核对归档，不启动新回合

```bash
.venv/bin/python -m experiments.check_v53
.venv/bin/python docs/check_route.py
cat docs/reviews/20261223_V53_A_v1.md
```

预期 294 个家族、555 个决定、15 个空集、30 个拒绝动作。A1 与 B2 合计 8 回合、160 个决定。若摘要或组数不符，查清单与版本，不用别批替换。

### 复核支持范围

```bash
.venv/bin/python -m experiments.review_v53
.venv/bin/python -m unittest discover -s tests -p test_review_v53.py
```

在 outputs/review_v53 新建目录。support.csv 按可见深度、模式和来源分层。constraints.csv 查 30 个拒绝的六项裕量，负值超界。flow.csv 是合成探针。families.csv 与 frames.csv 可追到家族和决定，figures 存覆盖图和指令曲线。

孔内拟合仅见 1.880 至 2.058 mm。0.85 至 1.15 mm 重叠区四类资料均无家族。跟随差用反馈减上次实发，原路径与累计命令分开。详见 docs/reviews/20261223_V53_v1.md。

### 复跑 A1 开发流程

```bash
OPENBLAS_NUM_THREADS=1 .venv/bin/python -m experiments.free_advance_v53
.venv/bin/python -m unittest discover -s tests -p test_free_advance_v53.py
```

终端打印 outputs/free_advance_v53 下的新路径。查 episodes.csv、decisions.csv 和同名轨迹。check_v53 默认读取原归档，改查新批次时用 --review 和 --trial 分别传入两类运行目录。

A1 正常三组均通过 5 mm、连续保持 100 ms 的独立计分。遮挡组缺观测停止。旧 B2 四组首步空集。未测接触恢复、主动转动或实机效果。T41、T42 仍暂停。下一项见 docs/route_b_v53_execution.md。

## V5.3 B　插销三平移与受阻恢复

### 只读复核与重新制表

```bash
.venv/bin/python -m experiments.check_translation
.venv/bin/python -m experiments.translation_report
.venv/bin/python -m unittest discover -s tests -p test_translation_v53.py
```

第一条只查归档轻偏心批次。第二条核对两批轨迹，在 outputs/translation_report 新建汇总目录，不启动物理回合。strata.csv 按工况统计，paired.csv 给出同组相对纯轴向的差值，loads.csv 列出载荷超限通道。figures 中实线为实际值，虚线为实发目标，点线为分叉后的原路径。

### 复跑开发仿真

```bash
OPENBLAS_NUM_THREADS=1 .venv/bin/python -m experiments.translation_v53
```

新目录在 outputs/translation_light。用 check_translation 的 --light 参数传入终端打印的完整目录，核对同轴、正负 X 和正负 Y 的实发方向、几何与保持。若轻偏心核查失败，不启动下一批。

```bash
OPENBLAS_NUM_THREADS=1 .venv/bin/python -m experiments.translation_v53 --large
```

大偏心在 outputs/translation_large。用 check_translation 同时传入 --light 与 --large 两个目录核对新结果。默认汇总始终读取原归档。查 episodes.csv 的 exit、loaded_s 和 final_hold_s，按 episode 查同名观测、轨迹与 decisions.csv。

### 读数边界

各法独立复位。轴向、视觉、XY 导纳和退回重对中分开报告。每段 100 ms，最多 80 段，连续保持至少 100 ms。提前超限不代表节省时间。载荷只用仿真示例界，未测实机或旋转，未使用正式留出。详见 docs/reviews/20261223_V53_B_v1.md。

## V5.3 C　单轴调姿与有限孔计分

### 复核已有结果

```bash
OPENBLAS_NUM_THREADS=1 .venv/bin/python -m experiments.pitch_review
.venv/bin/python -m unittest discover -s tests -p test_pitch_v53.py
.venv/bin/python docs/check_route.py
```

第一条核对归档、重算指令与有限几何，另在固定倾角三滑动轴模型回放平移指令。输出在 outputs/pitch_review 新目录。pairs.csv 查同组退出、峰值、刚性回放和理想间隙，mirror.csv 查镜像残差，figures/pitch.png 同列内比较。

### 复跑独立开发实验

```bash
OPENBLAS_NUM_THREADS=1 .venv/bin/python -m experiments.pitch_v53
```

终端打印 outputs/pitch_v53 下的新目录。重查新批次时给 pitch_review 增加 --source 参数和该目录。查 episodes.csv、decisions.csv、模型 XML 和回合 npz。程序不连接机械臂。汇总见 docs/reviews/20261223_V53_C_v1.md。

### 方向和边界

世界 Y 轴正转时，固定中心的下端向负 X 偏。lock 保持初始角目标，active 在前 400 ms 回正。两法都从同一位姿复位。插深按下端中心计，另查倒角、直孔和有限销侧面。先过线的边缘不能替代达到 5 mm 和连续保持 100 ms。

9 个主对照两法都完成。受限 4 组仅同号两组在保持初角时接触。16 个敏感性变体是重复条件。58 回合、116 次快照重放。出现恢复错误先核对步长、时间、延迟队列及模型版本。已知角、理想观测和接触力不能替代现场测量。

## V5.3 D　双向倾角与横移预算

### 复核登记批次

在项目根目录运行。复核读取已登记的预测和仿真批次，写入 outputs/biaxial_review 新目录。保留原批次。

```bash
OPENBLAS_NUM_THREADS=1 .venv/bin/python -m experiments.biaxial_review
.venv/bin/python -m unittest discover -s tests -p test_biaxial_v53.py
```

检查 comparison.csv 的 match、sensitive、travel_error_mm 及 reach_ 开头的首次到深载荷。pairs.csv 按同初态列出接触持续时间和回正减保持的时间差。登记批次 46 对、92 次启动、184 次快照重放。接触判断全部相符，14 次在敏感带，4 次对中路程比静态预计多 0.10 mm。

### 重新计算与仿真

```bash
OPENBLAS_NUM_THREADS=1 .venv/bin/python -m experiments.biaxial_plan
OPENBLAS_NUM_THREADS=1 .venv/bin/python -m experiments.biaxial_v53
```

第一条在 outputs/biaxial_plan 生成 cases.json、predictions.csv、minimum.png。第二条固定读取原登记预测，在 outputs/biaxial_v53 另存模型、episodes.csv、decisions.csv 与逐步 npz。复核新仿真时给第一段第一条命令追加 --source 和仿真目录。校验失败先查原始清单、模型和配置，变更设计需另行登记。

### 如何判断

lock 保持两角参考，active 用 0.4 s 回正。U 只限制尖端横向指令累计路程。shift_mm 是实际尖端净横移，center_mm 是销中心净横移。受力时两者都可超过 U。以非零接触力判断接触，另查 5 mm 插深、100 ms 保持与载荷。

24 个主对照中保持初角有 6 次接触，回正为零，两法全完成。其余 14 对为边界，8 对为敏感性检查。仅限仿真开发。详见 docs/reviews/20261223_V53_D_v1.md。

## V5.3 D2 与 E　路径决策和接触后恢复

### 复核已登记的 228 次启动

在项目根目录执行。输出位于 outputs/path_review 的新目录。程序会核对主批与导纳归档的校验值，重读主批历史，核对起点、横移预算、首次接触、啮合和恢复分支。

```bash
OPENBLAS_NUM_THREADS=1 .venv/bin/python -m experiments.path_review
.venv/bin/python -m unittest discover -s tests -p test_path_v53.py
```

summary.csv 分开列 A 等时和实际节拍、B 三类误差和 C 恢复。audit.csv 查 first_error_um、effective_over_um、same_trace。region.png 和 region.csv 比较同向偏心下名义与误差传播的策略。横轴偏心，纵轴预算。深红色表示无法确认无接触，仿真仍可尝试柔顺通过。

### 生成新开发批次

```bash
OPENBLAS_NUM_THREADS=1 .venv/bin/python -m experiments.path_v53
OPENBLAS_NUM_THREADS=1 .venv/bin/python -m experiments.path_supplement
```

outputs/path_v53 含 120 次动作对照、72 次误差对照、36 次接触后对照。outputs/path_supplement 另存 30 次低倾角和接触时间常数补查。复核入口固定原批次，复跑结果另看新目录。先查 protocol.md、design.json 与 plans.csv，再查 episodes.csv 和 events_branch.csv。C 的计划仅描述首次接触前。

### 读轨迹

npz 内 trace 每行依次为中心和双角、速度、控制目标各五列，上端世界系力和矩各三列，最后为穿透，均用 SI。phase 每 20 ms 一项。hold_s 若为空表示未进入指令保持段，合格仍需真实连续保持 100 ms。按 depth_m 和 engage_m 区分中心与最浅端缘。全程冲量包含首触。12 组腕矩对照逐步相同，量化复算仅作敏感性检查。详见 docs/reviews/20261223_V53_D2_v1.md。

## V5.3 D2　导纳、标定与现场测量准备

### 独立复算

```bash
OPENBLAS_NUM_THREADS=1 .venv/bin/python -m experiments.refresh_v53
OPENBLAS_NUM_THREADS=1 .venv/bin/python -m experiments.path_calibration
.venv/bin/python -m experiments.path_field
```

第一条在 outputs/refresh_v53 写入 fit.csv、selected.json 和 eval.csv。12 次调参与 64 次验证分开。检查 period_ms、gain、mu 和 stop。原参数两种刷新均完成 12/16，调参后均完成 16/16。该三平移补查另建静止起点。

第二条从 D1 归档拟合平移和单轴响应。在 outputs/path_calibration 看 summary.json、validation.csv 和 resolution.csv。力平衡残差为仿真内部核对。静态档差只描述相应历史记录。

### 独立测量表

第三条在 outputs/path_field 生成 template.csv 和 order_example.csv。方法顺序是均衡排程演示，行数无样本量含义。按 docs/field_D2.md 填表，用下列命令把路径换为真实 CSV 文件再执行。

```bash
.venv/bin/python -m experiments.path_field --source field_samples.csv
```

读取已有离线表，另存 residuals.csv。检查校准与验证是否重复使用日期、装夹和工件组合。逐条核对主机指令、内部目标与反馈之差，核查到达和生效时间。missing 保留缺测，禁止补零。resolve_40 和 resolve_80 仅比较 D1 的两处差额。没有实测时只生成空模板。

### 全量检查

```bash
VIEWER_GUI_TEST=1 OPENBLAS_NUM_THREADS=1 .venv/bin/python -m unittest discover -s tests
.venv/bin/python docs/check_route.py
```

GUI 测试需桌面显示。各入口只读本地数据或运行仿真，均不下发设备命令。T45 现场批准与测量版本仍待核实。

## 路线 B　三任务动作后果与排序空间

### 项目根目录复核

```bash
.venv/bin/python -m experiments.route_b_opportunity
.venv/bin/python -m unittest discover -s tests -p test_route_b_opportunity.py
.venv/bin/python docs/check_route.py
```

按 configs/route_b_opportunity.json 读取 T32 初评、T32c 曲面开发和 T32d 异形件开发。每次在 outputs/route_b_opportunity 新目录生成四张表。源清单缺失或校验错误时先核对原归档，不能以另一批替换。运行不读取 R4，不训练、不连接设备。

### 查四张表

- comparison.csv 按任务列父组、空集、后续分化与固定优先序差距。P、S、I 分别有 60、12、12 个父组。
- parents.csv 查 allowed、split、reversal 和 gap_B2。空集没有排序差值。
- actions.csv 按父组和动作列试次数、首段合格数和达到终点数。P 每项 4 次，S、I 各 1 次。
- pairs.csv 比较同父组同扰动的动作。先查 both_first_ok，再看 endpoint_split 和 early_reversal。多对动作不能增加独立父组数。

### 如何解读

P 的 368 条允许分支均未在短窗口完成。S 有 12 组首段合格且后续结果分化，失败均为慢速超时。I 的 55 条允许分支均达到夹持就位，未验证释放。三任务均未观察到首段进度更高却未到达、另一动作到达的严格反转。

fixed_gap 是在原允许集内，事后观察每组最优分数相对最佳统一优先序的均差。不同任务分数不可直接相加。详见 docs/route_b_research.md 的适用范围与独立消融设计。

## 路线 B　三任务同状态分支与实际终点

### 复核登记批次

项目根目录运行。第一条核对 24 个共同前缀和 88 条分支，第二条再纳入 24 条短时扰动分支，重算全部终点并制图。

```bash
.venv/bin/python -m experiments.fork_review
OPENBLAS_NUM_THREADS=1 .venv/bin/python -m experiments.fork_endpoints
.venv/bin/python -m unittest discover -s tests -p test_route_b_fork.py
```

在 outputs/fork_review 新目录查 summary_table.csv、parents.csv、pairs.csv 和 conflicts.csv。split 是同组两个首段合格动作的完成结果分化，reversal 要求进度严格反转。replicated 表示同一对动作在正负工况互换胜负且第二次保持方向。outputs/fork_endpoints 下的 endpoints.csv 列出首段末和首次越界时刻，examples.png 展示三任务样例。

### 新建仿真开发批次

```bash
OPENBLAS_NUM_THREADS=1 .venv/bin/python -m experiments.route_b_fork
OPENBLAS_NUM_THREADS=1 .venv/bin/python -m experiments.surface_pulse
```

分别写入 outputs/route_b_fork 和 outputs/surface_pulse。查 protocol.md、branches.csv、分组目录的 visible.json 与动作 npz。第一条复核命令可追加 --source 和新主批目录。终点复算固定登记批次。出现前缀或时序错误先检查批次、配置和传感延迟。

### 结果边界

P 检查插深、最浅啮合与保持，导纳另作全程对照。S 同切向请求，按力合格弧长计分，短时扰动另列。I 在 620 ms 撤去伺服与重力补偿，竖直导向仍在，释放后继续检查 120 ms。失败分支的空白滑移不表示零。全部为离线仿真，未训练。详见 docs/reviews/20261223_route_b_fork_v1.md。

## 路线 B　可见信息与动作选择复核

### 没有 outputs 也可运行

在项目根目录使用 Python 3。第一条仅用标准库，读取 docs/evidence/9371af3 内的小表，核对摘要、轨迹编号及规则选择结果。第二条需要项目仿真环境。

```bash
python3 -m experiments.info_export
.venv/bin/python -m unittest discover -s tests -p test_info_v53.py
```

应显示 404 条轨迹和 460 条规则选择。后者包括同一动作的重复查表。index.json 对 CSV 换行归一化后校验，traces.csv 保存原始 npz 摘要。表格不能重建动力学。无原始文件时不能声称重放过仿真。

### 如何查逐组结果

- parents.csv 和 old_branches.csv 查主批与补查的 32 个旧父状态。按 parent 和 action 联查，空白表示不适用或未发生。
- checks.csv 查重算终点。P 记录硬约束首次越界，S 记录在实际后续路径下已无法回补的时刻，I 记录旧计分器首次吸收失败。三个时间并非统一的在线预测值。
- candidates.csv 是相同 58 个执行候选的两种判定，closed.csv 是原来两法各自执行。未判并入拒绝时要同时读 missed 和 rejected。
- ablation.csv 与 choices.csv 查同菜单改选、改对、改错。separation.csv 的识别率假设已知两类均值与仿真噪声，不能当作实机分类准确率。
- matched.csv 比较曲面相同首段后的前行和回扫。peg_methods.csv 区分只停、纠偏、触发及整段导纳。

理论、计分和开发边界见 docs/reviews/20261223_info_v1.md。表格摘要不符时先检查版本与文件完整性。

## 路线 B　复跑分层消融与现场资料核对

### Linux 仿真开发环境

在项目根目录逐条运行。每条在 outputs 下的同名目录生成独立批次，保留失败和历史结果。info_geometry 还需 D2 原轨迹，info_surface 需原短时偏载补查。

```bash
export OPENBLAS_NUM_THREADS=1
.venv/bin/python -m experiments.info_geometry
.venv/bin/python -m experiments.info_peg
.venv/bin/python -m experiments.info_surface
.venv/bin/python -m experiments.info_slot
.venv/bin/python -m experiments.info_offset
```

依次检查 24 次连续几何对照、64 条插销分支、96 条曲面续行、48 条异形件二次决定和 60 条装夹偏差补查。各批独立看 branches.csv 或 episodes.csv。首段通过不能替代完整终点。I 的遮挡输入单独保存为 occluded.json。

### 复核登记原始数据

```bash
.venv/bin/python -m experiments.hardware_log_audit
.venv/bin/python -m experiments.info_review
.venv/bin/python -m experiments.info_evidence
.venv/bin/python docs/check_route.py
```

以上三个实验固定读取登记归档及旧资料，不自动选择最新批次。日志核对只读文件。outputs/info_review 查规则和时序，outputs/info_evidence 查终点与测量量级。生成小表的维护命令会重写本版小表，仅用于从完整登记批次重建。

```bash
.venv/bin/python -m experiments.info_export --export
```

没有动态测量时，触发误报率和漏报率保持未知。项目未接入设备，T45 资料仍待补证。全量测试入口见第 61 页。

## 遮挡下的腕矩复核

### 先查小表

```bash
python3 -m experiments.wrist_export
```

从项目根目录运行。只需标准库。docs/evidence/wrist_replication 下检查 144 条分支、5376 行决策汇总和 560 项完成率。rates.csv 选 reference、all，moment 应约 56.1%，plus 为 50%。小表可核计分，原始轨迹另存。

### 重新仿真与复算

```bash
export OPENBLAS_NUM_THREADS=1
RUN=$(.venv/bin/python -m experiments.wrist_replication)
.venv/bin/python -m experiments.wrist_review --source "$RUN"
```

RUN 自动保存新批次路径。每个父组有保持、正转和负转三个文件。outputs/wrist_review 查 parents.csv 的接触时刻和空成功集，contrasts.csv 查配对差。省略参数时读取登记原批次。以下导出仅用于用原批次重建小表。

```bash
python3 -m experiments.wrist_export --export
.venv/bin/python -m experiments.hardware_log_audit
.venv/bin/python -m unittest discover -s tests -p test_wrist_replication.py
.venv/bin/python docs/check_route.py
```

如缺原批次，使用新仿真路径复算，保留登记小表。测量档仅为仿真假设。日志核对只读，动作放行关闭。

## 遮挡时主动探触的等预算对照

### 离线查表

```bash
python3 -m experiments.probe_export
```

在项目根目录运行，核对 288 条分支、4368 行决策和 455 行汇总。docs/evidence/active_probe 的 rates.csv 选 reference 和 all。fixed 完成率 0.875，active 约 0.99967，probe 列是探触比例。每父状态 64 次测量重放。

### 从头生成一批并复算

```bash
export OPENBLAS_NUM_THREADS=1
RUN=$(.venv/bin/python -m experiments.active_probe)
.venv/bin/python -m experiments.probe_review --source "$RUN"
```

outputs/active_probe 每个父状态有等待与探触各三条分支。145 ms 选路径，205 ms 纠偏，925 ms 结束。outputs/probe_review 下 decisions.csv 查各路径次数，contrasts.csv 查主动组减对照组。省略参数时只读登记批次。缺原始轨迹时用新批次路径。以下导出会用登记批次重建小表。

```bash
python3 -m experiments.probe_export --export
.venv/bin/python -m unittest discover -s tests -p test_active_probe.py
.venv/bin/python -m experiments.hardware_log_audit
.venv/bin/python docs/check_route.py
```

sense_bad 只覆盖 60 ms 准备期。全程另查 overload 和 violation。测量档未实机标定。无设备控制。

## 探触选择、零偏和插销减载

### 离线复核与新批次

```bash
python3 -m experiments.choice_export
export OPENBLAS_NUM_THREADS=1
RUN=$(.venv/bin/python -m experiments.probe_choice)
.venv/bin/python -m experiments.choice_review --source "$RUN"
```

首行仅需标准库，读取 docs/evidence/probe_choice，核对 624 个轨迹索引、20160 行决策和 420 行汇总。其余三行生成新批次。在 outputs/probe_choice 查 432 条放置与 48 条插销分支。outputs/choice_review 下 rates.csv 选 hidden、bias，active 为 55.21%，calibrated 为 87.47%。time_ms 是计划用时，until_ns 为截至首次违规的冲量，单位 N·s。

### 登记批次的补查

```bash
.venv/bin/python -m experiments.choice_amplitude
.venv/bin/python -m experiments.choice_check
python3 -m experiments.choice_export --export
.venv/bin/python -m experiments.hardware_log_audit
.venv/bin/python -m unittest discover -s tests -p test_probe_choice.py
.venv/bin/python docs/check_route.py
```

以上前两行固定读取原归档，不自动选新批次。第一行重跑 28 μm 探触。第二行还需原补查轨迹、相邻工程的历史日志和标定表。查 outputs/choice_check 下 peg_pairs.csv、smaller_rates.csv 和 summary.json。第三行用登记批次重建小表。缺原始资料时只执行离线复核。未控制设备。

## 探触前预测几何可行性与选幅

### 离线验证和重新仿真

```bash
python3 -m experiments.size_export
export OPENBLAS_NUM_THREADS=1
RUN=$(.venv/bin/python -m experiments.probe_size)
.venv/bin/python -m experiments.size_review --source "$RUN"
```

第一行只需标准库，核对 docs/evidence/probe_size 的 576 条物理分支、10080 行决策和 210 行汇总。后三行生成独立目录，outputs/probe_size 查原始轨迹，outputs/size_review 查复算。省略路径时只读原登记批次。

### 比较选幅

rates.csv 筛选 combined、fine。predicted 为轴向力触发后预测选幅，position 为同一触发下位置补偿，force_40 为固定 40 μm。对比完成率约 77.70%、78.35%、74.45%。geometry 取消轴向力触发。geometry.csv 查几何评分与实际接触，contrasts.csv 查配对差，rate 用比例，time_ms 用毫秒。

```bash
.venv/bin/python -m unittest discover -s tests -p test_probe_size.py
.venv/bin/python docs/check_route.py
python3 -m experiments.size_export --export
```

末行仅用于从完整登记批次重建小表。缺原档时直接核对小表或生成新批次。首次违规冲量 until_ns 单位为 N·s。网格评分没有实机标定，触发和动作均为仿真。

## V5.4　毫米级三任务复核

### 从项目根目录核对

```bash
python3 -m experiments.mm_evidence
.venv/bin/python docs/check_route.py
```

第一行只需标准库。docs/evidence/mm_v54 的 rates.csv 按 task、group、profile、camera_mm、method 查。P 选 aligned、all、3。vision 完成 8/16，current 为 9/16，moment 为 16/16。rescued 和 lost 以同起点 vision 配对。all 已合并两种工况，不再加总。

### 重新仿真

```bash
export OPENBLAS_NUM_THREADS=1
.venv/bin/python -m experiments.mm_paired
.venv/bin/python -m experiments.mm_surface
```

新目录 outputs/mm_paired 与 outputs/mm_surface 下看 episodes.csv。P 和 I 的同一父状态先复制快照，相同轨迹共用一份文件。S 的 height 与 lateral 分别模拟高度和横向误差。所有任务按 0、1、3、5 mm 分层。偏航组禁止主动调姿。模拟参数见 configs/mm_paired_v54.json。没有设备动作。

### 检查限制

位置、动作、容差按毫米设计，积分仍连续。力和力矩分别用 N 与 N·m。真实槽位、几何合法性和计分表只供离线核对。实验只建模视觉残差，尚无实测相机标定。工作台旧演示保持原尺度。

## V5.4　配对证据与复测

### 在有登记轨迹的机器上运行

```bash
export OPENBLAS_NUM_THREADS=1
.venv/bin/python -m experiments.mm_control
.venv/bin/python -m experiments.mm_lateral
.venv/bin/python -m experiments.mm_evidence --export
.venv/bin/python -m experiments.hardware_log_audit
.venv/bin/python -m unittest discover -s tests -p test_mm_v54.py
```

前两项读取登记配对批次。outputs/mm_control 查同幅度和步长复验，outputs/mm_lateral 查左右探触。导出命令检查原始摘要、时序、前缀和峰值，重建登记小表与旧批 144 条几何核算。不会自动选择新批次。缺原轨迹只执行第 70 页的离线核对。日志审计只读相邻工程资料。

### 查一组镜像

在 docs/evidence/mm_v54 的 episodes.csv 选 P_base_3_0_0 与 P_base_3_4_0。看 left、right、vision、reobserve。前两个动作方向相反，单次平移 2 mm。pairs.csv 检查接触前输入差，sensitivity.csv 查步长差异。I 的 held、stable 分列夹持到座与释放稳定。S 的 coverage 为满足力带与横向带的弧长并集比例。

### 历史先导

```bash
.venv/bin/python -m experiments.scale_v54
.venv/bin/python -m experiments.surface_v54
```

以上仅复跑尺寸修订前的临时先导，分别查 outputs/scale_v54 和 outputs/surface_v54。不可与第 70 页的实验合并。

## V5.4　圆销变量隔离与时延补查

### 先查表，再按需重跑

```bash
python3 -m experiments.factorial_review
export OPENBLAS_NUM_THREADS=1
.venv/bin/python -m experiments.peg_factorial main
.venv/bin/python -m experiments.peg_factorial stress
.venv/bin/python -m experiments.peg_factorial numeric
```

首行只需标准库，核对 docs/evidence/peg_factorial 下的 3728 行计分。main 生成 100 个几何的两轮传感器条件。stress 分开检查重装方向、指令滞后、测量延迟和漂移。numeric 检查时间步、网格和接触时间常数。新批次在 outputs/peg_factorial_ 加批次名的目录下看 episodes.csv。

### 固定登记批次

```bash
.venv/bin/python -m experiments.factorial_lag
.venv/bin/python -m experiments.factorial_review --export
.venv/bin/python -m unittest discover -s tests -p test_peg_factorial.py
.venv/bin/python docs/check_route.py
```

lag 复算原 40 ms 指令滞后组，查 outputs/factorial_lag。导出命令核对原始摘要和物理轨迹，并重建登记表。缺原归档时只用离线核对或另跑三批。

rates.csv 选 main、first、5。moment4 完成 32/32，moment 完成 30/32。contrasts.csv 比较同行程及同信息，menus.csv 查同一起点是否有完成差异。不得将两轮噪声计为两套独立几何。

## V5.4　异形件转动与曲面横坡

### 查看计分或重新仿真

```bash
python3 -m experiments.cross_check
export OPENBLAS_NUM_THREADS=1
.venv/bin/python -m experiments.cross_v54
.venv/bin/python -m experiments.cross_surface
```

首行离线核对 144 条偏航分支、256 次曲面跟踪及 496 行配对选择。重跑后分别在 outputs/cross_yaw 和 outputs/cross_surface 看 yaw.csv 与 surface.csv。曲面回合含接近、退让、再接近和跟踪。

### 核对原始数据

```bash
.venv/bin/python -m experiments.cross_check --export
.venv/bin/python -m experiments.hardware_log_audit
```

第一行仅用于从登记原批次重建 docs/evidence/peg_factorial 下的跨任务表。第二行只读核对历史日志。cross_pairs.csv 按 parent 配对，gain 和 loss 对应同父状态的改善与损失。

I 在 yaw.csv 查 0、±6° 和夹持到座、释放后稳定。新视觉帧在 1180 ms 到达，遮挡时角度为空。S 在 surface.csv 比较 uniform 和 guide。4 mm 为单次横移指令，dy_mm 为零代表保持。横坡为合成几何，当前模型没有测量真实工件表面。

### 现场资料

docs/field_6600fc0.md 列出待校准量、独立验收设计和失配处置。项目仍为离线仿真，指令、载荷和时限不得用于真实设备。

## V5.4　峰值重放与横向导纳

### 复核已有表格

在 doosan_contact_learning 根目录运行。前两行仅用 Python 标准库，不启动仿真。最后一行测试时钟、指令重放、饱和和复位。

```bash
python3 -m experiments.response_review
python3 -m experiments.response_robustness
.venv/bin/python -m unittest discover -s tests -p test_peg_response.py
```

预期核对 256 对重放、640 条导纳分支和 1280 条参数敏感性分支。docs/evidence/response 中 numeric_summary.csv 的 full 是完整回合最大峰值差，fixed 和 online 各取共同时间窗内的最大绝对差。三者不能直接相加。

### 读取原轨迹

```bash
.venv/bin/python -m experiments.response_review --raw
.venv/bin/python -m experiments.response_robustness --raw
```

原轨迹保存在 outputs 下的 response_numeric、response_stress、response_sensitivity。缺文件时按 index.json 和 sensitivity.json 找相应批次。没有原轨迹时可以复核汇总，但无法复核逐帧力。

### 重新仿真

```bash
export OPENBLAS_NUM_THREADS=1
.venv/bin/python -m experiments.peg_response numeric
.venv/bin/python -m experiments.peg_response stress
.venv/bin/python -m experiments.response_sensitivity
```

每条命令新建独立目录。先核对 episodes.csv 和 summary.json。只有要替换精选表时，才向 response_review 传 --export 及前两次目录名，向 response_robustness 传 --export 及第三次目录名。使用目录末段，按上述次序操作。

### 新对话恢复

在项目根目录输入「继续项目开发V2」。按 docs/继续项目开发V2.md 核对阶段与下一项。

### 判读范围

stress_summary.csv 中 moment 与 moment4 表示当前六轴 2 和 4 mm。off 保留原内环。robustness.csv 的 minus50 为各方法平均冲量减固定阻尼 50 的平均冲量，单位 N·s。oracle 为事后选取每组完成分支最低冲量的平均值。核对完成和截断后再比较。仅供仿真，禁止用作设备参数。

## V5.4 圆销首步选择

### 从项目根目录复核

```bash
.venv/bin/python -m experiments.first_step_review
.venv/bin/python -m experiments.first_step_review --raw
.venv/bin/python -m unittest discover -s tests -p test_first_step.py
```

第一条按 docs/evidence/first_step/episodes.csv 重算 choices.csv 和 summary.csv 并逐行比对。预期 600 个父状态，238 行汇总。第二条还核对 1800 条原轨迹、共同前缀、可见帧、时间和冲量。缺轨迹时按 index.json 查看 outputs/peg_first_step 下对应批次。

### 重跑仿真

```bash
export OPENBLAS_NUM_THREADS=1
.venv/bin/python -m experiments.peg_first_step
```

新目录含 config.json、protocol.md、episodes.csv、manifest.json 和各父状态的 0.npz、2.npz、4.npz。核对 summary.json 和运行状态。仅在替换精选数据时执行下行，将 RUN_ID 换成新目录末段。

```bash
.venv/bin/python -m experiments.first_step_review --export RUN_ID
```

### 读表

first 和 repeat 是同一批几何的两个噪声种子。camera_mm 为视觉误差，shift_mm 为沿误差方向的装夹偏移，all 为合计。hold 直接下插，step2 和 step4 强制退让并按当前六轴方向平移。gate4 和 gate2 在信号弱时保持。adaptive 通过门槛后按横向力选幅。oracle 使用未来结果，只作上限。

wins 和 losses 相对 gate4 统计新增完成和丢失完成。truncated 统计载荷或超时截断。impulse_ns 和 time_s 为含失败的均值。delta 列仅在双方完成时计算本方法减 gate4，单位 N·s 和秒，空白表示没有共同完成回合。

预期 gate4 两轮各完成 300/300。posthoc.csv 单列事后探索 weak2，在 0.5 至不足 1 N 时选 2 mm。平均冲量降低约 4%，平均多用 52 ms，尚待独立复验。

详见 docs/reviews/20261223_first_step_v1.md。仅限开发仿真。

## V5.4 圆销弱接触规则复验

### 核对已发布结果

在项目根目录执行。第一行只需精选表，第二行需要原始轨迹，第三行检查规则边界和统计分母。

```bash
.venv/bin/python -m experiments.weak_review
.venv/bin/python -m experiments.weak_review --raw
.venv/bin/python -m unittest discover -s tests -p test_weak.py
```

前两行应各显示 1600 pairs 105 summary rows verified。docs/evidence/weak 下的 index.json 标记批次，episodes.csv 每个实际动作一行，pairs.csv 每个父状态一行。若轨迹缺失，按批次检查 outputs/peg_weak 下的父状态同名 NPZ 文件。a0、a2、a4 为动作幅值，单位 mm。同一动作共用轨迹。

### 复跑开发仿真

```bash
export OPENBLAS_NUM_THREADS=1
.venv/bin/python -m experiments.peg_weak
```

命令打印新目录，检查 manifest.json 中的 completed、protocol.md 和 summary.json。仅需替换精选结果时，将 RUN_ID 换成新目录末段并执行下行。

```bash
.venv/bin/python -m experiments.weak_review --export RUN_ID
```

### 读表

打开 summary.csv，前五列全为 all 的行是总计。按 seed_group、mount_mm、delay_ms、noise、camera_mm 查子组。stress 仅增加力与力矩噪声。分层合计不能再次求和。

gate4 按六轴信号保持或纠偏 4 mm。weak2 在轴向读数达到 0.5 且低于 1 N 时改为 2 mm。false_trigger 是该读数对应的真实轴向力落在区间外的次数。no_contact 是其中真实合力为零的次数。

win、loss 表示相对 gate4 新增、丢失完成。both 是共同完成数，均值与差值只在双方完成时计算。delta 为 weak2 减 gate4，单位 N·s 和秒。changed_delta 另限动作发生变化，分母为零时留空。

预期 gate4 完成 1533 次、weak2 完成 1518 次。筛选 pairs.csv 中 loss 为 True 的 15 行。worse 表示首步后名义误差增加，away 表示指令指向远离目标的一侧，均为事后几何诊断。

仅限开发仿真。详见 docs/reviews/20261223_weak_v1.md。

## V5.4 圆销纠偏方向估计

### 核对结果

在项目根目录执行。第一条比较精选表，第二条加查轨迹与独立终点计分，第三条运行本步测试。

```bash
.venv/bin/python -m experiments.direction_review
.venv/bin/python -m experiments.direction_review --raw
.venv/bin/python -m unittest discover -s tests -p test_direction.py
```

前两条应各核对 19200 行策略记录。docs/evidence/direction 下有 index.json、episodes.csv、pairs.csv 与 summary.csv。复核还需 docs/evidence/weak 的索引和分支表。缺少原轨迹时，按对应索引中的批次名检查 outputs/peg_direction 或 outputs/peg_weak。

### 重跑开发仿真

先核对第 76 页的弱接触批次。仿真复用其单帧轨迹，对新增分支检查决策前缀。每次运行创建新目录，内有配置、方案、上批索引、分支表和按父状态命名的 NPZ 文件。

```bash
export OPENBLAS_NUM_THREADS=1
.venv/bin/python -m experiments.peg_direction
```

核对 manifest.json 与 summary.json。仅替换精选结果时，将 RUN_ID 换成新目录末段执行下行。

```bash
.venv/bin/python -m experiments.direction_review --export RUN_ID
```

### 读表与追溯

在 summary.csv 筛选 factor 为 all。original 与 fresh 各 1600 个父状态，每个状态比较 gate4、weak2 两种触发和三种方向处理。single 用末帧，mean4 用四帧均值，guard 在两个方向夹角至少 90° 时保持，其余沿用末帧。相同动作共用轨迹。

win、loss 相对各自 single，gate_win、gate_loss 统一相对 gate4 单帧。delta_ns 与 delta_s 只在双方完成时计算本方法减各自单帧，单位 N·s 和秒。空白表示没有共同完成回合。

在 pairs.csv 以 subset 查 weak_loss 或 both_failed，再按 parent 和 method 找 episodes.csv 与同名轨迹键。worse 表示名义误差增大。angle_deg 是末帧和四帧方向夹角，source 记录方向依据的变化，force 是横向力，moment 是腕矩。保持时这些方向没有执行。

预期 gate4 的 mean4 新批完成 1587/1600，win 为 39，loss 为 3。仅限开发仿真，详见 docs/reviews/20261223_direction_v1.md。

## V5.4 圆销纠偏触发消融

### 结果复核

在项目根目录执行。第一行复核精选表，第二行逐轨迹检查四帧时序、采样真值、指令和终点。第三行运行专项测试。

```bash
.venv/bin/python -m experiments.trigger_review
.venv/bin/python -m experiments.trigger_review --raw
.venv/bin/python -m unittest discover -s tests -p test_trigger.py
```

前两条各核对 14400 行策略记录。精选表在 docs/evidence/trigger 下。复核还需 docs/evidence/direction 的索引和分支表。若缺少轨迹，按对应 index.json 的 run 查 outputs/peg_trigger 或 outputs/peg_direction 下的同名批次。

### 重跑

先复核第 77 页的方向消融批次。程序从该批次复用相同动作的轨迹，补跑缺少的分支和两组新开发种子。输出新批次目录，检查 manifest.json、previous.json、protocol.md 和 summary.json。

```bash
export OPENBLAS_NUM_THREADS=1
.venv/bin/python -m experiments.peg_trigger
```

仅需替换精选结果时，将 RUN_ID 换成新目录末段，执行下行。

```bash
.venv/bin/python -m experiments.trigger_review --export RUN_ID
```

### 读表

summary.csv 中筛选 factor 为 all。original 和 fresh 是方向消融的两批，confirm 为新开发种子。每批 1600 组。last 按末帧触发，mean 按四帧均值触发，rescue 仅在末帧轴向达标但方向不足时用均值补判方向。触发后统一沿四帧方向纠偏 4 mm。

added、removed 为相对 last 新增和取消的纠偏。win、loss 为新增和丢失完成。delta_ns 和 delta_s 只在双方完成时计算本方法减 last，单位 N·s 和秒。没有共同完成时留空。subset 下的 small 为视觉误差 0 或 1 mm，miss 为 last 未纠偏且失败。用 pairs.csv 的 parent 和 method 追溯 episodes.csv 和 NPZ 轨迹。

预期 confirm 的 mean 完成 1600/1600，win 为 5，loss 为 0。前两批 mean 仍有 14 次截断。仅限开发仿真，详见 docs/reviews/20261223_trigger_v1.md。

## V5.4 圆销四动作与数值复核

### 从项目根目录复核

```bash
export OPENBLAS_NUM_THREADS=1
.venv/bin/python -m experiments.menu_review
.venv/bin/python -m experiments.menu_review --raw
```

均应显示 5500 个父状态、64 个基线失败和 140 次数值复核。第一条读取 docs/evidence/menu、direction、trigger 和 docs/f76c03a_peg_failures.csv。第二条还查原轨迹，耗时较长。缺少轨迹时按 menu/index.json 中的 run 查 outputs/peg_menu 和 outputs/menu_numeric。

### 看原 14 个失败

打开 docs/evidence/menu/reviewed14.csv，每个 parent 四行。vision 继续下插，mean2 和 mean4 取四帧方向，forced4 取末帧方向。peak_n 为峰值合力，impulse_ns 为冲量，time_s 为时间，progress_mm 和 depth_mm 为最深与最终深度。8 例存在完成动作，6 例全失败。success 空白表示四项均失败。

coverage.csv 的 history 是三批合计。main 不含末帧方向，full 包含。oracle 是事后可完成数，gated_oracle 限制在线可选动作。summary.csv 的 wins 和 losses 相对 baseline。numeric_summary.csv 检查结局翻转，strict_numeric.csv 为同动作 13 对。详见 docs/reviews/20261223_menu_v1.md。

### 重跑

先核对第 77、78 页的原始批次。下面两条命令各打印一个独立目录。

```bash
.venv/bin/python -m experiments.peg_menu
.venv/bin/python -m experiments.menu_numeric
```

核对两份 manifest.json 和 summary.json。只在替换精选表时用下行，将 MAIN_ID 和 NUM_ID 依次改为上述两次目录末段。全量重跑需要额外磁盘空间，旧数据保留。

```bash
.venv/bin/python -m experiments.menu_review --export MAIN_ID NUM_ID
```

## V5.4 异形件平移、转角与遮挡恢复

### 复核

```bash
export OPENBLAS_NUM_THREADS=1
.venv/bin/python -m experiments.joint_review --raw
.venv/bin/python -m experiments.recovery_review --raw
```

预期各有 96 个父状态，分别 864、1152 条记录。去掉 --raw 可只核对精选表。按 docs/evidence/joint 和 recovery 中的 index.json 查 outputs/joint_yaw、outputs/yaw_recovery。先核对九动作，再核对恢复实验。若旧分支不一致，先检查 peg_factorial/yaw.csv 与第 73 页旧批次。

### 读表

joint/parents.csv 的 triple 与 nine 表示 2 mm 三转角和全部九项中能完成的数量。feasible 每项用横移毫米数和偏航角度表示。方向编号 0 每组 6 个起点均无成功动作。joint/summary.csv 筛选 block 为 all、mm 为 2。hidden 保持偏航，visible 第一复看帧可见，recovered 第二帧恢复可见，legacy 沿用旧遮挡。各自分母均为 48。

recovery/summary.csv 筛选 block 为 all，shift 是复看后 X 轴夹持参考偏移。yaw 沿力觉方向并按复看角度转动，xy 同时按复看位置估向，fallback 在方向夹角至少 60° 时改用位置。win 和 loss 相对 yaw。无偏移时 xy 两组完成 48 和 36 次。夹持漂移为仿真假设。详见 docs/reviews/20261223_joint_v1.md。

### 重跑与替换

```bash
.venv/bin/python -m experiments.joint_yaw
.venv/bin/python -m experiments.yaw_recovery
```

仅需替换精选表时，将两个 ID 换成对应新目录末段，按顺序执行。

```bash
.venv/bin/python -m experiments.joint_review --export JOINT_ID
.venv/bin/python -m experiments.recovery_review --export RECOVERY_ID
```

## f76c03a 现场资料与同步表

### 只读核验和生成空表

```bash
.venv/bin/python -m experiments.hardware_log_audit
.venv/bin/python -m experiments.field_f76
.venv/bin/python -m unittest discover -s tests -p test_f76_actions.py
```

首条核对本地历史文件，结果在 outputs/hardware_log_audit。原资料缺失或摘要不符时保留报错，不改历史文件。当前 13 份来源、691 行，仍缺两份停止触发原帧。第二条创建 outputs/field_f76 新批次，template.csv 为空表，summary.json 显示 15 个通道，已核实分辨率 0 个。第三条运行专项测试。上述入口不向设备发送指令。

### 检查已有的同步记录

复制 docs/field_f76c03a.csv 表头到独立工作文件，字段说明见 docs/field_f76c03a.md。仅在已有同步测量记录时，将 INPUT.csv 换为实际路径。

```bash
.venv/bin/python -m experiments.field_f76 --source INPUT.csv
```

按输出目录查 residuals.csv 和 summary.json。camera_error_mm 为可见帧的相机横向误差，grasp_offset_mm 为相对夹持变化。sensor_lag_ms、feedback_lag_ms 只代表配对时间差。tip_mx_nm 等为按登记力臂换点后的矩。时间用秒，力用 N，矩用 N·m，力臂用 mm。

### 排查

单次重装只能属于 fit 或 check 之一。按 mount_id、run_id、frame_id 排查重复，按 sample_s 检查顺序，确保到达不晚于采用。遮挡用 visible=0，位置观测留空。缺测保留标识和 missing_reason。空表不能作为测量证据。

T43 触发原帧和 T45 审批材料仍待补。现场结论与仿真分开记录。此表不能用于设备动作放行。

## V5.4 异形件连续恢复与时间预算

### 复核现有结果

在项目根目录执行。第一条按精选分支重算配对表和汇总。第二条加查快照前缀、轨迹摘要、观测时序、指令、截断和终点。第三条运行本步专项测试。

```bash
export OPENBLAS_NUM_THREADS=1
.venv/bin/python -m experiments.sequence_review
.venv/bin/python -m experiments.sequence_review --raw
.venv/bin/python -m unittest discover -s tests -p test_yaw_sequence.py
```

前两条应各显示 288 parents, 9216 branches verified。记录共享相同轨迹。若缺少原轨迹，按 docs/evidence/sequence/index.json 中的 run 查 outputs/yaw_sequence 下同名批次。按 parent 找 NPZ 文件，digest 是数组键。

### 读表

在 docs/evidence/sequence/summary.csv 中筛选 seed、shift、view 为 all，reference 为 once。cost 取 60 或 240 ms，每档每策略 1152 个条件。once 只复看一次，look 在高位再看，retry 受阻退让后再看，exit 退让后信息不全则退出。view 为 none、xy、yaw、both，依次表示二次观测均遮挡、仅位置、仅偏航、均可见。

retry 在两档分别完成 944 和 825 次。win 与 loss 表示相对参照挽回和丢失完成，delta_ms、delta_ns 仅在共同完成时比较耗时和冲量，win_ms 是挽回回合的平均总时长。按 pairs.csv 找反例，再用 episodes.csv 核对 sample、arrival、end_ms 与 reason。timeout 表示 3800 ms 时限耗尽，held 为 True 仍需通过释放稳定检查。

### 重跑开发仿真

```bash
.venv/bin/python -m experiments.yaw_sequence
```

核对新目录的 manifest.json、protocol.md、episodes.csv 和 summary.json。只在替换精选表时，将 RUN_ID 换成新目录末段执行下行。

```bash
.venv/bin/python -m experiments.sequence_review --export RUN_ID
```

仅限仿真。详见 docs/reviews/20261223_sequence_v1.md。

## V6.0 · 历史审计与理论复核

### 从项目根目录执行

本机已备好两个环境。项目 .venv 负责旧归档读取与轮廓导出。静态求解使用 .venv-v60。新机器缺后者时用 Python 3.13 建立。

```bash
python3.13 -m venv .venv-v60
.venv-v60/bin/python -m pip install numpy==2.3.5 scipy==1.17.0
```

第一条运行静态复核和回归测试（含一个旧仿真快照）。有完整旧 NPZ 时第二条还会复核 S0、翻转表和力矩。批次名须新建，重复执行时换名。均不连接设备。

```bash
bash experiments/check_v60.sh static_03
bash experiments/check_v60.sh e0_03 --archive
```

### 检查已归档结果

```bash
d=outputs/v60/20261224_e0_02
(cd "$d" && sha256sum -c SHA256SUMS)
sha256sum -c "$d/inputs.sha256"
cat "$d/independent.log" "$d/flips.log" "$d/probe.log"
```

| 产物 | 验证与限制 |
|---|---|
| raw/audit.json | 288 父状态、9216 行，旧成功位不一致 0 |
| flips.csv | 108 行失去成功，27 条不同轨迹，保留旧时限 |
| regression.log | 新增 7 项回归，截止等号通过，同帧停止优先 |
| independent.csv | 86 项静态核验，含 27 点合成精度边界 |
| probe_groups.csv | 96 组，未发现力矩降低当前最坏代理成本 |

### 接续

读 docs/V60/work/README.md、theory.md、predictions.md 与 tasks.csv。缺归档只跑静态项。出现未解释矛盾先核对判据、坐标和摘要。实际力矩标定和独立工艺验收待补，禁止将代理预算解释为毫秒。

## V6.0 · B01 开发矩阵与信息权限

### 检查已登记批次

项目根目录运行。登记只写计划，不步进仿真、不访问设备。配置见 configs/recovery_v60.json，协议见 docs/V60/work/B01.md。

```bash
d=outputs/v60/20261224_b01_01
(cd "$d" && sha256sum -c SHA256SUMS)
sha256sum -c "$d/inputs.sha256" "$d/theory.sha256"
wc -l "$d/planned.csv"
.venv/bin/python -m unittest discover -s tests -p 'test_v60*.py' -v
```

### 重新生成计划

另选一个不存在的目录。新计划包含表头共 5185 行，首批 8 个父状态计入 144 个父状态。程序应显示 executed 0。

```bash
.venv/bin/python -m experiments.v60_design outputs/v60/b01_copy_02
```

| 检查 | 预期与故障处理 |
|---|---|
| 条件覆盖 | 每父状态 36 行，方向或种子重合时停止并检查历史设计 |
| 信息权限 | 未来帧删改或乱序不改变当前输入，停止后无决策 |
| 四帧力觉 | 必须有四个不同且有效的采样号，检查时钟与帧龄 |
| 模态切换 | 256 种阈值组合与直接判定一致，等号可使一段消失 |

### 判读

本次 V6 专项测试 17 项。观察窗口与预算阈值的验证见 docs/V60/work/theory.md 第 5 节。代理成本未换算为毫秒。登记表包含隐藏情景，禁止直接传给策略。策略适配与等时盲法复核见第 85 页。

## V6.0 · B02/B03 策略兼容和等时盲法

### 检查归档

项目根目录运行。保留旧档和 E0 计分，未执行新 S1 矩阵。

```bash
d=outputs/v60/20261224_b023_02
(cd "$d" && sha256sum -c SHA256SUMS)
sha256sum -c "$d/inputs.sha256"
cat "$d/summary.json"
```

### 本地复核

第一条含单个旧起点的 MuJoCo 快照回归。第二条需要旧 NPZ 和 E0 的 raw/conditions.csv。第三条复算研究包。后两条须用新批次名。

```bash
.venv/bin/python -m unittest discover -s tests -p 'test_v60*.py' -v
.venv/bin/python -m experiments.v60_replay outputs/v60/b023_copy_03
bash experiments/check_v60.sh b03_math_copy_03
```

| 结果 | 核对方式 |
|---|---|
| decisions.csv | 9216 行，分支、纠偏与退出匹配旧记录 |
| pairs.csv | 每档 288 对，75 对复看，未复看也纳入 |
| summary.json | 名义几何下 60 ms 净增 55，240 ms 净增 0 |
| 测试 | V6 专项 22 项，独立数学比较 86 项 |

### 解释与排错

D 直接继续，W 等时屏蔽新图像，V 使用新图像。若前缀或到达时刻不一致，先核对原始档案和观测队列。若快照摘要不符，检查 MuJoCo 及数值环境。不得据历史截断轨迹推算延长后的成功。

B4/B5 参数与适用条件见 docs/V60/work/B023.md。下一步先核对 8 个父状态的计时、资源和独立终点。尚未验证实机。

## V6.0 · B04 首批资源和宽松预算复核

### 只读复核

从项目根目录运行。需要 B01 计划表和本批 8 份 NPZ 及事件记录。

```bash
d=outputs/v60/20261224_b04_01
(cd "$d" && sha256sum -c SHA256SUMS)
sha256sum -c "$d/inputs.sha256" "$d/checks.sha256"
.venv/bin/python -m experiments.v60_pilot_review "$d" | diff - "$d/verified.json"
.venv/bin/python -m unittest discover -s tests -p 'test_v60*.py' -v
```

### 重新执行首批

仅离线仿真，需要 B02/B03 的 summary.json。使用新目录。按计划标记选择 8 个父状态，所有预算重新步进，不覆盖旧批次。

```bash
r=outputs/v60/b04_copy_02
OPENBLAS_NUM_THREADS=1 .venv/bin/python -m experiments.v60_pilot "$r"
.venv/bin/python -m experiments.v60_pilot_review "$r"
```

| 产物 | 本批预期 |
|---|---|
| episodes.csv | 288 条计划记录与 96 条宽松对照 |
| verified.json | 384 条复核，73 个不同轨迹摘要，800 次决策 |
| resources.json | 四进程耗时与内存，机器不同会改变读数 |
| S1_103.json | 对比固定与比例纠偏的读数、提交时间和动作 |

### 判读

3800 ms、240 ms 延迟下退让重试通过 4/8，5000 ms 下通过 7/8。若摘要、事件顺序或截止前缀不一致，先核对环境和计划。详情见 docs/V60/work/B04.md。首批只检查资源和机制，不作实机推断。

## V6.0 · B04 复跑与纠偏归因

### 核对仓库快照

从项目目录执行。第一条仅用 Python 标准库，读取仓库所附的回合表、附加诊断表和静态三元组。第二条还要求项目仿真环境。

```bash
python -m experiments.v60_b04_summary
.venv/bin/python -m unittest discover -s tests -p 'test_v60*.py'
```

### 从公开输入重建

使用新的批次名。由旧 look/both 汇总重建延迟规则，仅复跑 B04 的 8 个父状态。归档含轨迹、事件和摘要，保留原 384 行和附加 272 行各自的分母。

```bash
r=outputs/v60/b04_review_local_01
export OPENBLAS_NUM_THREADS=1
.venv/bin/python -m experiments.v60_b04_audit "$r"
.venv/bin/python -m experiments.v60_b04_summary "$r"
sha256sum -c "$r/audit_inputs.sha256" "$r/pilot/inputs.sha256"
```

| 检查项 | 预期 |
|---|---|
| pilot/episodes.csv | 384 行，73 个轨迹摘要 |
| diagnostics.csv | 128 条选路、48 条交叉、96 条控制 |
| cross.csv | 068 仅换偏航可过，103 仅换平移可过 |
| static_gaps.csv | 96 组最坏成本，真值优势均低于容差 |

### 如何判读

high_prop 为固定高位复看加比例纠偏。三档计划预算下它与 B5 均通过 48/48。各档复用同一批起点。完整分析见 docs/V60/work/B04_audit.md。

若前缀或摘要不符，核对输入版本、步长与 MuJoCo 数值环境。输出目录已存在时换新名。该复跑不需要原机未上传的 B04 轨迹，无法替代对那些原始文件的核验。

## FastTrack · D 形件选路和冻结批次

### 默认只核验，不再扩批

从项目目录运行。需要本地原始批次。原 8 个发现起点单列，报表只含其余 136 个起点。A 固定高位复看加比例纠偏，B 为原 B5，C 只改首轮选路。注意这里的字母是方法名。

```bash
d=outputs/v60/20261224_fast_01
sha256sum -c "$d/inputs.sha256"
(cd "$d" && sha256sum -c SHA256SUMS)
.venv/bin/python -m experiments.fasttrack_shadow "$d"
.venv/bin/python -m unittest discover -s tests -p 'test_fasttrack*.py'
```

### 从保存的轨迹重算比较

使用新输出目录。重算方法选择和配对表时不步进动力学。报告与两张图使用同一批次已有的 analysis 目录。

```bash
.venv/bin/python -m experiments.fasttrack_compare "$d" "$d/check_02"
.venv/bin/python -m experiments.fasttrack_report "$d" "$d/report_02"
```

### 仅在需要复现开发归档时

使用空闲新批次名。八进程运行，禁止用新结果回改本次分层阈值。

```bash
r=outputs/v60/fast_reproduction_02
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 .venv/bin/python -m experiments.fasttrack "$r"
.venv/bin/python -m experiments.fasttrack_compare "$r" "$r/analysis"
.venv/bin/python -m experiments.fasttrack_shadow "$r"
.venv/bin/python -m experiments.fasttrack_report "$r" "$r/report"
```

原计划 4896 行、两路线对照 1632 行、宽松诊断 2176 行。C 复用已验证的同起点路线，不另计独立样本。若前缀、时序或摘要不符，先核对脚本、依赖与输入。结论见 docs/V60/work/fasttrack_results.md。

## FastTrack · 现场先导与无命令核验

### 先核对资料

本页没有设备控制入口。读取 docs/V60/work/field_pilot/README.md 和原始 36 行先导模板。生成工具只接受尚未启动的模板，不覆盖已填写资料。

```bash
.venv/bin/python -m experiments.fasttrack_field outputs/v60/field_check_02
```

| 结果 | 用途 |
|---|---|
| ABC 36 | 低歧义与临界各 6 组，每层六种排列各一次 |
| AB_24.csv | 不纳入 C 时保留原相对顺序，不能后补 C |
| D_channels.csv | 位置、偏航、就位间隙、滑移、时钟、腕力与腕矩 |
| started 0 | 表格检查没有启动任何机器人回合 |

### 解释限制

模拟回放仅检查记录、停止后的事件顺序及动作一致性。实机需核实驱动与唯一发令方、设备与审批范围、两次停止触发记录、计量分辨率、时钟与独立释放验收。现场负责人及工艺阈值待补。缺失读数不得填零。

实测参数与先导规模按 docs/V60/work/fasttrack_scope.md 对照原项目依赖。不使用仿真载荷或延迟设置设备。若 C 无独立决策或未满足工艺要求，保留两法先导准备，不将仿真结果作为现场放行依据。

## D 型模型 · STL 与 PLY 离线核查

### 只读检查

从项目根目录运行。读取 model/model1.stl 和 model/model2.ply。指定尚不存在的输出目录。代码针对这两份文件的二进制格式与轮廓，模型改版后应核对新的几何约定。

```bash
d=outputs/v60/model_geometry_02
.venv/bin/python -m experiments.model_geometry "$d"
diff docs/V60/work/model_geometry/geometry.json "$d/geometry.json"
.venv/bin/python -m experiments.d_outer_check
```

### 结果

| 检查项 | 本批读数 |
|---|---|
| geometry.json | 两个文件的摘要、源坐标尺寸与点到面的距离 |
| profile.png | 外轮廓、贯通孔与侧面盲孔的投影视图 |
| STL | 800 个三角面，外包 62 × 86 × 40 |
| PLY | 10014 个点，最大表面距离约 0.0000073 |
| 中孔 | 顶点半径 25，48 段网格，对边距离约 49.893 |

### 参数边界

已确认单位 mm，整件沿 Z 轴入外形槽。检查差异时先比较文件摘要，再核实单位与导出坐标。点云与网格吻合不代表独立计量通过。新轮廓与原理想 D 件不同，原间隙、质量、槽深与偏航结论不能直接移用。详见 docs/V60/work/model_geometry/README.md。

新配置 configs/d_outer_62x86_v1.json 仅供几何核对。假设各边外扩 2 mm、偏航 ±6° 且只能公共平移，最优最坏裕量约 −1.436 mm。夹具新设计见下页。本入口不改冻结配置，不运行装配仿真，不访问设备。

## D 型夹具 V1 · 中心柱与槽口倒角

### 离线复核

在项目根目录执行。图纸和 STEP 生成时使用不存在的新目录。仅查看结果可直接打开 docs/V60/work/fixture_v1/README.md、fixture.pdf 和 cad/seated.step。

```bash
.venv/bin/python -m experiments.d_fixture
.venv/bin/python -m unittest discover -s tests -p 'test_d_fixture.py'
.venv/bin/python -m experiments.d_fixture_sheet outputs/sheet_02
```

### 可选三维导出

单独使用 CadQuery 2.6.1 环境，已安装时只执行最后一行。导出程序复读零件体积与装配实体数，并检查名义居中装入时的实体交叠。失败后检查目录是否已存在及参数是否一致。

```bash
python3 -m venv outputs/fixture_env
outputs/fixture_env/bin/python -m pip install cadquery==2.6.1
outputs/fixture_env/bin/python -m experiments.d_fixture outputs/cad_02
```

### 核对读数

| 项目 | 设计值或理论边界 |
|---|---|
| 槽深与直壁 | 20 mm，六边各外扩 5 mm，入口 C1 |
| 主柱 | Ø40 × H30，顶端 C2，柱顶高出槽口 10 mm |
| 居中纯偏航 | 直壁约 6.99°，入口约 8.48° |
| 对照 | 固定 H30 比 C0.3 与 C2，再固定 C2 比 H20、H30、H40 |

具体读数见 cad/checks.json。设计参数见 configs/d_fixture_concept_v1.json。几何边界不能作为设备指令。夹爪撤离、工作台连接、材料、公差、强度与现场验收均待确认。未改冻结试验。

## D 型夹具 V2 · 单边 3 mm

### 复核与导出

项目根目录执行，三维环境安装见第 91 页。默认复现 V1，命令前的版本变量仅对本行生效。导出到新目录，已有目录不会覆盖。

```bash
.venv/bin/python -m unittest discover -s tests -p 'test_d_fixture.py'
D_FIXTURE_VERSION=2 .venv/bin/python -m experiments.d_fixture
D_FIXTURE_VERSION=2 .venv/bin/python -m experiments.d_fixture_sheet outputs/v2_sheet
D_FIXTURE_VERSION=2 outputs/fixture_env/bin/python -m experiments.d_fixture outputs/v2_cad
```

### 检查产物

查看 docs/V60/work/fixture_v2/ 下的 fixture.pdf、cad/seated.step、cad/checks.json 和 README.md。V2 参数文件为 configs/d_fixture_concept_v2.json。

| 复核项 | 预期读数 |
|---|---|
| 外槽 | 直壁 68 × 92，入口 70 × 94，深 20 mm |
| 中心柱 | Ø44 × H30，C2 顶面 Ø40，理想孔 Ø50 |
| 居中偏航 | 直壁约 4.11°，入口约 5.53° |
| 横移 4 mm | 理想直段内外均缺 1 mm |
| 居中偏航 5° | 槽口可进，直壁缺约 0.63 mm |

### 适用范围

底板保留原接口。V1 作宽松对照。先检查实测误差和装夹重复性，再复核夹指撤离、机台安装与加工公差。仅做名义几何检查，未放行加工或实机。

## D 型夹具 V2 · 首触与纠偏反例

### 离线检查

项目根目录执行。版本变量只对本行有效。未指定 V2 时程序拒绝使用默认的 5 mm 配置。无需 CAD 环境或设备。

```bash
D_FIXTURE_VERSION=2 .venv/bin/python -m experiments.d_contact_check > outputs/contact_v2.json
diff docs/V60/work/fixture_v2/contact.json outputs/contact_v2.json
.venv/bin/python -m unittest discover -s tests -p 'test_d_*py'
```

### 核对结果

同环境下 diff 应无输出。详见 docs/V60/work/fixture_v2/contact.md。八个起点各列五个净动作，另求连续平移的最优裕量。负值表示保持该截面姿态时存在干涉。

| 项目 | 读数 |
|---|---|
| 横移 ±4 mm | 柱倒角首触时工件底面高 29 mm |
| 偏航 ±5° | 共用 X 平移约 +0.741 mm 可过直壁 |
| 偏航 ±5.4° | 平移最优余量 −0.109 mm，入口仅余 0.091 mm |
| 左侧斜面 | 理想无摩擦，偏航镜像时轴向力归一化的 Z 力矩反号 |

### 使用边界

先核查装夹、轮廓、姿态和计量误差。首触为理想几何预测，力矩比值仅在建立正载荷后有定义。截面通过不等于实际就位。未验证夹爪、台面或接触控制，未放行加工或设备。

## V6.0 · 公共动作理论回归

### 离线运行

在项目根目录运行。需要 requirements.txt 中的 SciPy。结果只覆盖凸外槽直壁和固定纠偏角。

```bash
.venv/bin/python -m experiments.v60_common_action > outputs/v60_common_action.json
.venv/bin/python -m unittest discover -s tests -p 'test_v60_common_action.py' -v
```

### 核对结果

| 检查 | 预期读数 |
|---|---|
| 旧件闭区间 ±6° | 公共余量约 +0.857119 mm |
| 旧件仅端点 ±6° | 公共余量约 +0.859027 mm |
| 旧件三状态 | 公共余量 −0.15 mm，两两为正 |
| 矩形理论例 | VF 临界 1.233014 mm，完全辨识 0.2 mm |

执行记录及文件摘要见 docs/V60/work/theory_execution/README.md。真实观测歧义、内孔、连续角与执行路径尚未验证。数值结果不代表实际成功，不发送设备指令。

## V6.0 · 中心孔与外槽联合截面

### 离线复核

项目根目录执行，计算需要 SciPy。该程序不连接设备。

```bash
.venv/bin/python -m experiments.v60_bore_action > outputs/v60_bore_action.json
diff docs/V60/work/theory_execution/bore_results.json outputs/v60_bore_action.json
.venv/bin/python -m unittest discover -s tests -p 'test_v60_bore_action.py' -v
```

### 预期读数

|算例|连续角下界至上界 mm|
|---|---|
|共同偏航 ±5°|+0.1111 至 +0.1574|
|共同偏航 ±5.4°|−0.1092 至 −0.0629|
|±5.4° 各自单例|约 +1.0085 至 +1.0548|
|共同平移 ±4 mm|−1.0048 至 −0.9537|

说明和条件见 docs/V60/work/theory_execution/bore.md。按孔心轴转动，平移各 ±2 mm、转角 ±2°。名义理想圆孔、直壁和固定动作域下计算。输出字段包含动作、外槽与内孔余量及角网格误差；数值仅供理论研究。

### 限制

真实观测、加工及装夹误差、接触路径、动作时间与释放尚未核实。48 边形孔以内切圆给出保守下界。外槽间隙增加时，固定中心柱可使联合余量达到平台，不能无条件线性外推。

## V6.0 · 决策导向感知理论主线

### 离线复算

从项目根目录执行。算例是有限的合成状态和抽象时间，无硬件访问。

```bash
.venv/bin/python -m experiments.v60_decision_theory > outputs/v60_decision_cases.json
diff docs/V60/work/theory_execution/decision_cases.json outputs/v60_decision_cases.json
.venv/bin/python -m unittest discover -s tests -p 'test_v60_decision_theory.py' -v
```

### 预期结果

|情形|VF 最小保证时间|VFM 最小保证时间|
|---|---:|---:|
|力矩改变动作|6|3|
|公共动作已足够|2|3|
|额外感知太慢|6|7|
|状态存在所有动作失败|无穷|无穷|

详见 docs/V60/work/theory_execution/decision_mainline.md。多个状态必须在同一个读数下构成相容组。代码的 None 代表已知失败，研究包 frontier_menu.py 的 None 代表未知。

### 适用范围

限定有限情景、单次观测与动作、固定费用和成本表。真实误差覆盖、因接触改变状态、动态执行和实机按时释放仍待验证。工件尺寸筛选暂缓。

## V6.0 · 观测和成本不确定性

### 离线复核

项目根目录执行。这里使用有限合成数据与抽象时间，不需要硬件。

```bash
.venv/bin/python -m experiments.v60_uncertainty > outputs/v60_uncertainty.json
diff docs/V60/work/theory_execution/uncertainty_cases.json outputs/v60_uncertainty.json
.venv/bin/python -m unittest discover -s tests -p 'test_v60_uncertainty.py' -v
```

### 检查结果

|情形|模型内判定|
|---|---|
|外包造成假重叠|UNKNOWN|
|共同读数确证且没有公共动作|INFEASIBLE|
|完成时间恰为预算|FEASIBLE|
|动作结果未知|UNKNOWN|
|感知耗时范围跨越预算|UNKNOWN|
|额外通道丢失且共同读数冲突|INFEASIBLE|

### 使用边界

详见 docs/V60/work/theory_execution/uncertainty.md。上下界和状态覆盖必须另行验证，结果只在所列假设下成立。JSON 中成本端点 null 代表无穷，经验覆盖不能视为确定性覆盖。模型缺失真实状态时，读数仍可能落在非空相容组。

## 跨对话接续 · 开启 V70 任务

新对话输入“开启V70任务”，按项目接续规则读取 docs/开启V70任务.md。推荐将工作区打开到 doosan_contact_learning 项目目录，确保可以读取 AGENTS.md 和接续文件。若工作区未加载本项目，直接提供接续文件的路径或内容。

### 记忆内容

V7.0 方案和执行包已提供。D05 有轴向目标和视觉等待仿真，完整 D01–D05 尚未签收；需补充接触期变化、物理恢复及真实接口再推进 D06。具体加工尺寸及正式协议尚未锁定。

### 离线验证

在项目根目录执行，不连接机器人。

```bash
.venv/bin/python -m unittest discover -s tests -p 'test_v60_decision_theory.py' -v
.venv/bin/python -m unittest discover -s tests -p 'test_v60_uncertainty.py' -v
```

继续工作前核对最新用户指示、计划和工作区。历史测试、理论预测及名义工装不代表实机已验证。

## V7.0 · 复盘与 D01 范围草案

V7.0 的研究入口为 `docs/V70/Doosan_V70_Research_Plan.md`，现状与未决条件见 `docs/V70/D01_现状复盘与范围.md`。正式协议、工艺阈值与现场许可尚未冻结。旧 B04 的开发结果不等于 V7 的正式实验。

在项目根目录执行以下离线检查，不连接机器人：

```bash
.venv/bin/python docs/V70/Doosan_V70_Kit/verify_v70.py
.venv/bin/python -m unittest discover -s tests -p 'test_v60_decision_theory.py' -v
.venv/bin/python -m unittest discover -s tests -p 'test_v60_uncertainty.py' -v
```

第一条输出 JSON：合成 LML 的 `max_abs_error` 应小于 1e-10；旧 D 形两个端点约 0.859027 mm，整个区间约 0.857119 mm。后两条分别运行 5 项和 6 项测试。仅验证合成算术及静态几何，不表示实机或完整控制器验证。依赖缺失时检查项目虚拟环境中的 NumPy、SciPy，不要修改机器人环境。

## V7.0 · D02 公式与输入核对

查看 `docs/V70/D02_公式与输入核对.md` 中的原文链接、差异表和输入字典。VFAL 与 LML 原实验的 19 维输入不同；VFAL 轴向目标随当前力读数变化。内部契约暂拟采用 m、rad、N、N·m，几何工具采用 mm 与 rad，使用前必须显式换算并核对力矩参考点。

在项目根目录执行 `.venv/bin/python docs/V70/Doosan_V70_Kit/verify_v70.py` 可复算合成例，与 `docs/V70/Doosan_V70_Kit/checked_examples.json` 对照；结果限于合成算术，不代表作者代码复现。源码、现场时钟、坐标和噪声标定仍待确认。

## V7.0 · D03 离线在线接触模型

在项目根目录执行以下命令，不连接机器人：

```bash
.venv/bin/python -m unittest discover -s tests -p 'test_v70_lml.py' -v
.venv/bin/python -m experiments.v70_lml_check
```

第一条应通过 5 项测试。第二条输出合成 JSON：96 个样本的 `max_mean_error` 约 3.3e-15、`max_covariance_error` 约 4.5e-17，首个预测发生在测量之前；留存结果见 `docs/V70/work/d03_lml_synthetic.json`。数值可能随计算库有微小差异。

调用说明见 `docs/V70/D03_离线在线模型.md`。模型只接收已经归一化、白化的数据，由调用方保证时间戳真实和同一时钟域；不能替代设备标定、动作确认或现场许可。

## V7.0 · D04 开发仿真预测复核

在项目根目录执行以下命令；仅离线读取历史仿真，不连接机器人：

```bash
.venv/bin/python -m unittest discover -s tests -p 'test_v70*.py' -v
.venv/bin/python -m experiments.v70_d04_review
```

应通过 18 项测试（缺少历史轨迹时集成测试会跳过）。第二条重算并覆盖 `docs/V70/work/d04/metrics.csv` 和 `summary.json`；需要保留上次文件时先自行复制。连续接触 Fz 的 RMSE 约为持续性 0.01854 N、冻结 0.04827 N、在线 0.03480 N，完整分轴偏置、RMSE 和 99 分位见 CSV。耗时随本机负载变化。

协议与限制见 `docs/V70/D04_轨迹评估协议.md`、`docs/V70/D04_动态轨迹预测复核.md`。载荷为理想仿真量，时间跨度 1 ms，指令为目标代理，未完成真实传感白化、滑移分层及现场验收。在线学习优势声明暂停，保留持续性和冻结模型对照。

## V7.0 · D05 周期基线与首周评审

在项目根目录执行，不连接机器人：

```bash
.venv/bin/python -m unittest discover -s tests -p 'test_v70*.py' -v
.venv/bin/python -m experiments.v70_d05_demo
```

测试应通过 18 项（缺少历史轨迹时集成测试会跳过）。第二条重跑 MuJoCo 开发例，覆盖 `docs/V70/work/d05/` 中当前轨迹、决策日志及评分；首轮失败保存在 `first_attempt/`。当前示例应得到 `reason: ok`、2740 ms、峰值约 8.296 N；浮点末位可能因环境变化。

首轮释放时下落撞击并触发载荷保护，修订后单条对中轨迹才通过评分。详见 `docs/V70/D05_周期基线与首周评审.md`；这是事后修订的仿真单例，不是独立通过率。时变力目标、完整恢复、计时和真实传感接口尚未验收，D05 未签收。

## V7.0 · D05 轴向目标与视觉恢复

从项目根目录执行以下离线命令：

```bash
.venv/bin/python -m unittest discover -s tests -p 'test_v70*.py' -v
.venv/bin/python -m experiments.v70_d05_recovery
```

应通过 18 项测试（缺少历史轨迹时集成测试会跳过）。第二条覆盖 `docs/V70/work/d05_recovery/`，输出五组仿真：名义例约 2750 ms 通过；短遮挡等待 160 ms 后恢复，约 2910 ms 通过；长遮挡以 `vision_timeout` 退出；另测保持期视觉及力觉故障。原 `work/d05/` 首次失败及旧修订轨迹不受影响。

详见 `docs/V70/D05_轴向目标与视觉恢复.md`。五个例子是同一仿真起点，不是独立通过率；目标变化另有历史接触力只读重放，物理退让、现场标定和完整时序仍待验收。

## V7.0 · D05 问题检查与修复

释放触发现在使用已到达的位姿；保持期间持续检查视觉、力觉和位姿。视觉丢失后恢复需重新计满保持时间，力觉丢失则退出。旧结果留在 `docs/V70/work/d05/revised_before_audit/` 和 `docs/V70/work/d05_recovery_previous/`。

从项目根目录执行以下命令，离线重算：

```bash
.venv/bin/python -m unittest discover -s tests -p 'test_v70*.py' -v
.venv/bin/python -m experiments.v70_d05_contact_replay
```

应通过 18 项测试（历史轨迹缺失时集成测试跳过）；重放输出 221 个样本、其中 76 个前一时刻接触力非零，覆盖 `docs/V70/work/d05_contact_replay/`。详见 `docs/V70/D05_问题检查与修复.md`。重放不执行动作，不能证明真实闭环效果。

## V7 主动辨识与接触配对复核

2026-12-26　项目根目录执行。只运行离线仿真，未接入机械臂。先核对归档和独立评分。

```bash
sha256sum -c docs/V70/work/p0/SHA256SUMS
.venv/bin/python -m experiments.v70_verify
.venv/bin/python -m unittest discover -s tests -p 'test_v70*.py'
```

如需重算，在项目副本依次执行。会覆盖同名开发产物。coarse 目录保留旧版。重新压缩的文件摘要可能改变，复核时还应比较 CSV 内逐条轨迹的摘要。

```bash
.venv/bin/python -m experiments.v70_active
.venv/bin/python -m experiments.v70_pairs
.venv/bin/python -m experiments.v70_edge
.venv/bin/python -m experiments.v70_sensitivity
.venv/bin/python -m experiments.v70_decisions
.venv/bin/python -m experiments.v70_verify
```

打开 docs/V70/work/p0/README.md。prediction.csv 分阶段列出六轴误差。pairs.csv 与 edge/pairs.csv 按父状态、相机误差和方法查找 digest，再从对应 p编号.npz 按摘要取轨迹。decisions.csv 列出相对 A 首个不同指令。审计失败时先核对版本、摘要及前缀，保留旧数据。

28 个常规起点 A 与 V7 均通过。128 个边界组合严格评分为 126 与 128。两处差异在允许 1 微米穿透时消失。禁止据此认定正式收益或实机可用。

## 装配力学 · 快速上手

单独启动装配编辑器。保留 T06–T09 的原入口。以下命令在项目根目录执行。

```bash
./run_assembly.sh
```

![实际运行的双爪夹取](assets/assembly_grip.png)

默认打开双爪夹取。选中最后一项「被夹工件」，按空格。第一段合拢，第二段向上抬升。1.6 s 左右再按空格暂停。左下显示接触合力与各对象的力，右侧为设计初值，三维视图下方显示实时位姿。

### 为什么夹得很紧，合力却很小

左右防滑垫各作用约 5.65 N，横向分量方向相反。工件约 0.281 kg，此时接触合力约 2.69 N，主要沿 +Z。选中单个防滑垫可看反作用力。点击「接触点明细」查看逐点分量。

### 选择示例

「示例」可切换双爪夹取、杠杆冲击、偏载压合、自由落体、D 型件、倒角轴套及空白装配。无设备连接。第 108–109 页查建模与位姿，第 110 页查材料与运动，第 111 页查导入，第 112–113 页查力和验证。

## 装配力学 · 从空白建模

```bash
./run_assembly.sh --demo empty
```

单击「添加零件」。可选草图拉伸、长方体、圆柱、球体、套筒、矩形孔板和 D 型槽框。新件默认固定。选「草图拉伸」后点「编辑 XY 轮廓」。

![局部草图编辑](assets/assembly_sketch.png)

### 画一个 L 形件

点击「清空画布」，按图中顺序输入六行坐标，或设每格 1 mm 后按需要改坐标。点网格可追加顶点，首尾自动闭合。可用单个简单凹多边形，支持 3–128 点。删除重复点、连续共线点及交叉边。

点击「完成草图」，厚度填 16 mm，选钢并点「应用并复位」。以局部 XY 原点为基准，上下各拉伸 8 mm。保留图中默认顶点时体积 24480 mm³，按 7850 kg/m³ 计算约 0.192168 kg。缺口可容纳其他零件。

### 组合更复杂的零件

用多个单件组合，再把从件设为「刚接」。要圆孔或矩形通孔可直接用套筒和矩形孔板。草图只支持单环直线轮廓，不支持多孔布尔切削。

## 装配力学 · 六自由度编辑

![拉伸件旋转手柄](assets/assembly_rotate.png)

| 操作 | 效果 |
|---|---|
| 单击三维零件或装配树 | 切换选中件和测力对象 |
| 观察模式左拖 / 右拖 / 滚轮 | 旋转视角 / 平移视野 / 缩放 |
| 平移或旋转 → 拖彩色圆点 | 编辑初始位姿，松开生效 |
| R / 视角菜单 | 重新取景 / 俯视、正视、侧视 |
| 空格 / 单步 / Home | 运行暂停 / 走一个物理步 / 复位 |
| Ctrl+N / O / S / D | 配合 Ctrl 新建、打开、保存、复制 |
| Ctrl+Z / Ctrl+Y / F1 | 撤销 / 重做 / 手册 |

在「零件」页输入或点箭头调整世界 XYZ 毫米及绕固定 X、Y、Z 依次旋转的角度。基本体原点在中心。图中红 X、绿 Y、蓝 Z。与视线平行的轴难拖动，可先转动相机。切换到位姿工具会复位仿真。变更尺寸后按 R 重新取景。

编辑完点「应用并复位」。切换零件、运行或保存会提交未应用的参数。设计变更会清空仿真轨迹。删除父件时，从件按原始世界位姿改为固定。保存的 JSON 包含初始参数和嵌入网格，重新打开从零时刻开始。

## 装配力学 · 运动和材料

![选择左夹爪设置轨迹](assets/assembly_motion.png)

| 方式 | 参数和行为 |
|---|---|
| 固定 | 保持世界位姿。两个固定件之间不求接触力 |
| 自由 | 世界初速度和角速度，可加恒力及力矩 |
| 伺服 | 两段或多段平滑增量，线刚度、角刚度、阻尼比、释放时刻 |
| 铰链 / 滑轨 | 单轴约束，设局部轴、限位、驱动和阻尼 |
| 刚接 | 指定独立父件，维持装配偏置，支持一级刚接 |

左爪先沿 X 走 16.5 mm，耗时 0.85 s，再沿 Z 走 38 mm，耗时 1.15 s。右爪横向相反。驱动采用重力补偿、五次平滑插值和弹簧阻尼跟踪。虚线为目标路径，碰撞会改变实际运动。

选材料后可改密度、滑动系数和扭转摩擦长度。摩擦取较大值。质量填 0 按密度和几何计算，正数覆盖并同比缩放惯量。换材料不会取消手动质量。橡胶垫也按刚体计算。

## 装配力学 · 导入与碰撞体

```bash
./run_assembly.sh --demo d
```

![D 型件与 V2 槽框](assets/assembly_d.png)

支持二进制和文本 STL、三角形或凸面 OBJ、STEP / STP。STL 与 OBJ 先选源单位，STEP 经 CadQuery 转成毫米网格。原点为包围盒中心，导入后初始固定。缩放在「零件」页修改。STEP 装配导为一个件，独立运动需分件导入。最多 20 万三角面，优先使用闭合且法线一致的实体。

### 孔、槽和盲孔

凸包会封孔。「沿 Z 拉伸顶面」以最高水平面的 1–1000 个三角形贯穿全高，保留顶面孔槽，忽略侧孔和变截面。切换「碰撞体」对照。复杂凹件可用多个简单形状刚接。闭合网格按原三角面估算惯量，未闭合网格按凸包估算。

示例取 model/model1.stl、V2 配置和简化底板。工件偏 X 4 mm。铝合金假设下质量约 0.329 kg。与实验中心的 V7 研究模型分开保存。

## 装配力学 · 接触力与记录

```bash
./run_assembly.sh --demo press
```

![偏载压合显示接触力](assets/assembly_press.png)

选择压头并运行，1 s 时约 15.00 N。红点是接触位置，黄箭头为各对象对选中件的合力方向，标签为模长。箭尾取各点按力大小加权的中心，箭长无固定比例。沿视线看不到方向时转动相机。

左侧显示三轴合力及对选中件原点的力矩，含力臂叉乘与接触扭矩。均在世界系，不含驱动力、关节反力或重力。刚接从件单独统计。两侧夹力可能抵消。「合力暂停」只比较选中件合力模长，单步可越过阈值。

### 记录保留范围

曲线显示近 2 s。导出 CSV 保存最近 60000 个样本，含时间、位置、四元数 wxyz、点数、力与力矩及各对象分力和法向力之和。峰值自选中或复位开始累计。切换、复位或应用前先导出。默认目录为 outputs/assembly/。完整批次记录见实验中心。

## 装配力学 · 验证与故障排查

### 脱离窗口复算

```bash
./run_assembly.sh --demo drop --time 0.4 --csv outputs/assembly/drop.csv
./run_assembly.sh --demo drop --step-ms 0.25 --time 0.4 --csv outputs/assembly/fine.csv
./run_assembly.sh --time 1.6 --snapshot outputs/assembly/grip.png
./run_assembly.sh --demo grip --part 3 --time 2 --csv outputs/assembly/pad.csv
```

--scene 后接装配 JSON，与 --demo 二选一。--part 从 1 开始，默认最后一个。--time 单位 s，取最近物理步。--csv 单独使用无需窗口，--snapshot 使用离屏渲染。

| 检查 | 预期或处理 |
|---|---|
| 0.5 kg 落体 | 约 0.096 s 首触，0.4 s 时 Fz 约 4.905 N |
| 夹取时工件下滑 | 检查垫间距、质量、摩擦和行程 |
| 没有读数 | 确认选中实际接触的件、碰撞体及运动方式 |
| 工件掉出画面 | 网格无支撑力，添加固定底板，按 R 取景 |
| 接触尖峰或发散 | 减小初始穿入、步长、刚度或目标速度 |
| 实际播放慢 | 速度为目标上限，简化模型与接触面 |

两条落体命令分别用 0.5 和 0.25 ms 步长。稳态同为 4.905 N，峰值约为 343 和 303 N。环境页可调重力、步长、接触时间常数和阻尼比。默认 0.5 ms 步长、3 ms 时间常数、阻尼比 1。时间常数至少为步长两倍。关节限位同为软约束。高速或极薄接触可能漏检。

## 装配力学 · 自由摆放与撤销

```bash
./run_assembly.sh --demo press
```

![自由摆放](assets/assembly_drag.png)

| 自由摆放模式 | 操作 |
|---|---|
| 左拖工件 / 右拖工件 | 在视图平面平移 / 转动工件 |
| Ctrl + 左拖 / Shift + 左拖 | 水平平移 / 沿世界 Z 升降 |
| 拖空白处 / 中键 / 滚轮 | 旋转视角 / 平移视野 / 缩放 |
| Esc / Ctrl+Z / Ctrl+Y | 取消本次拖动 / 撤销 / 重做 |

固定件也可编辑。移动父件会带动刚接从件。单独拖动从件改变装配偏置。松开提交一次编辑。调整后按空格从初始姿态仿真。暂停时按 Home 回到初始姿态，重新选择「自由摆放」继续调整。撤销面向编辑。需要回放时，在实验中心从该设计重算并保存轨迹。

## 实验中心 · 运行与回放

```bash
./run_assembly.sh --center
```

![D05 五组恢复与载荷回放](assets/assembly_recovery.png)

从编辑器点「实验中心」会暂停仿真并应用草稿。左上选方案，点「运行实验」。右侧保留最近完成的结果，计算进度见底栏。「终止」只停止当前后台计算。可从「示例参数」载入三套设置，均不覆盖编辑器中的设计。

| 操作 | 结果 |
|---|---|
| 选结果行 / 通道 | 默认跳至峰值，图中青色为当前轨迹 |
| 对比下拉框 | 叠加本组观测、指令或同批另一策略，按绝对时间对齐 |
| 空格 / 速度 / 左右键 | 播放暂停 / 倍速 / 进度条获焦后逐帧定位 |
| 点曲线、拖进度条 | 暂停并定位，首触为合力首次大于 0.000001 N |
| 曲线上滚轮 / 双击 | 放大局部时间段 / 还原全程，放大时跟随光标 |
| 跳转事件 / 首触 / 峰值 | 定位采集、分支、释放等。超出轨迹时停在边界 |
| 左拖 / 右拖 / 滚轮 / R | 转动相机、平移、缩放、重新取景 |
| 打开记录 / 结果目录 / 导出 ZIP | 打开 report.json、查看本批文件或打包 |

## 装配力学 · 数值微调与轨迹表

```bash
./run_assembly.sh --part 2
```

![伺服件四段运动](assets/assembly_trajectory.png)

位置、角度、尺寸、材料参数、环境参数、暂停阈值和实验数值均支持键盘输入与点击箭头。长按连续步进，Ctrl 加速。位置每次 0.1 mm，角度每次 1°。草图坐标、扫描列表、中断区间可先点某个数，再点右侧箭头调整。列表仍可整段粘贴。

### 让双爪夹起、停留和放回

选左夹爪，进入「运动 → 编辑多段轨迹」。在第二行之后插入两段，按图填入等待和下降。右夹爪做同样修改，保留第一段相反的 X 增量。点「使用此轨迹」后应用并复位。表格优先于原两段。清除轨迹表可恢复原设置。每行按世界轴增量运动，到点速度为零，单段旋转走最短弧。

```text
duration_s,dx_mm,dy_mm,dz_mm,rx_deg,ry_deg,rz_deg
0.4,0,0,0,0,0,0
1.3,0,0,-38,0,0,0
```

导入 CSV 替换整表，时长必须为正。释放时刻是从仿真起点计的秒数，0 关闭。到时撤去控制和重力补偿，保留速度，刚接子件一起运动。要模拟张爪需另设张开轨迹。

## 实验中心 · 自建装配和六维力控

```bash
./run_assembly.sh --demo press --study scene --settings configs/assembly_press_feedback.json
```

![三档刚度与 8 N 目标力](assets/assembly_feedback.png)

「示例参数 → 偏载压合」选压头为测量件和扫描对象。三档线刚度为 2、4、6 N/mm。1 s 开始沿 Z 调整位置，目标 +8 N，调整限幅 ±5 mm。1.15–1.25 s 停采。点第二行选 Fz_N。约 2 s 时三档读数都接近 8 N。对照峰值约为 8.46、15.38、20.85 N。

### 用自己的模型

打开装配并选中测量件。扫描对象可另选。指定质量、滑动摩擦、位姿、刚度、释放时刻、步长等一个变量，输入多组数值。质量为 0 启用密度。偏移与角度为初始增量，其余取值为绝对参数。每组从相同设计重算，重复次数决定种子数量。每批最多 128 次。

仿真步长不超过采样周期。局部测点用 mm，力矩按随动测点换算。合力、力矩阈值用真值，填 0 关闭。还可查看法向力之和、测点与原点位置、四元数、线速度和角速度。

默认世界轴，local_ 表示随件轴。obs_local_ 用采样时的姿态转换已到达的观测，箭头仍为世界系真值。power_W 是接触力与测点速度的点积加力矩与角速度的点积。summary.csv 含接触功和三轴冲量。

## 实验中心 · V7 夹具与分支

```bash
./run_assembly.sh --study p0
./run_assembly.sh --study p0 --settings configs/assembly_p0_edge.json
```

![V2 边界分支与公共截面余量](assets/assembly_p0.png)

「示例参数 → V7 边界」运行母场景 9、偏差 1。点 V7，对比 A，选截面裕量并跳到「指令首次偏离 A」。737 ms 首次超过 0.2 N，750 ms 采图，770 ms 到达，1463 ms 首次出现不同指令。A 末段最小余量约 −0.218 μm，V7 约 0.861 mm。允许 1 μm 后两者都通过，不能据此认定真实收益。

「配对」可从 28 个母场景中选一个运行 12 种策略。「边界」选 16 个起点之一及 8 个相机偏差之一，比较 7 种策略。「敏感性」从两例选一个，对比 A 和 V7，可改摩擦、接触常数与种子偏移。

V2 原模型限 XYZ 和偏航，含多边形孔柱。观测按采样延迟与原种子重建。验收采用原积分后位姿。回放将积分前位姿与对应载荷对齐，截面裕量不判定当前高度有无接触。最长有载按合力大于 0.2 N 的连续时间计。项目定义和限制见第 106 页。

## 实验中心 · S0 几何可行性

```bash
./run_assembly.sh --study geometry
./run_assembly.sh --demo d --study geometry --settings configs/assembly_v2_section.json
```

![六边外槽和同心理想孔柱](assets/assembly_section.png)

选旧 D、V2、矩形、自定顶点或当前测量件的局部 XY 凸包。误差状态每行写 X、Y、偏航，单位 mm、mm、°。各状态叠加偏航半宽与平移误差圆盘。为所有状态找同一平移与补偿角。图示一处最差姿态，表格按最差裕量降序。

旧 D 默认 ±6° 连续误差取最差值，补偿角 0° 时 X 约 −1.051750 mm，裕量 0.857119 mm。仅取端点会高估。计算对每个顶点和槽边求整个偏航区间上的最大投影。启用孔柱需给定同心圆半径。圆孔条件用切平面逼近并用实际径向距离复核。

「V2 孔柱」示例为 ±5.4° 两个离散状态，各轴 ±2 mm。候选间距 0.5°，最佳候选约 −0.109158 mm。区间上界为正，不能由此排除候选之间有解。可缩小角间距。此分析只查最终平面包含，不处理非凸缺口、侧孔、路径和力。

## 实验中心 · 在线辨识与故障恢复

```bash
./run_assembly.sh --study predict
./run_assembly.sh --study recovery
```

![V7 主动激励预测结果](assets/assembly_model.png)

「六维预测与辨识」选 D04 复核历史 48 个母场景，24 个拟合，24 个评估。选 P0 重新生成 24 条 V2 激励，前 12 条拟合，后 12 条评估。按阶段和通道查看样本数、RMSE、偏差和绝对误差 P99。单位为 N 或 N·m。P0 持续接触 Fz 的沿用前帧、冻结、在线误差约为 0.263、0.268、0.260 N。切换段另查，不能用单项数字决定优劣。

「D05 闭环与故障恢复」保留旧 D 的理想输入开发例。可选标准五组或自定视觉与力觉中断区间。起止用毫秒，左闭右开，0,0 为关闭。标称约 2750 ms、8.296 N，短中断暂停 16 帧，长中断以 vision_timeout 退出。落座期断力觉以 wrench_unavailable 退出。决策 CSV 中轴向目标为归一化值，回放 target_N 已换算成 N。

## 实验中心 · FastTrack 与 P / I 配对

```bash
./run_assembly.sh --study fasttrack
./run_assembly.sh --study paired
```

![同一快照下的恢复分支](assets/assembly_fasttrack.png)

FastTrack 按原开发清单选 136 个母场景之一，设 3600、4200 或 5000 ms 预算，复看 60、240 ms 或全部。8 种策略可单跑或同批比较。每条从同一物理快照恢复，逐点检查前 1400 ms 并交叉核验终点。决策文件保留观测和阶段。A、B、C 分别指高位、接触后和复看后。

P 为圆件，I 为旧异形件。可选视觉误差 0、1、3、5 mm 与方向 0–7，base 或 stress 档。I 可选零偏航或按方向偏转。13 种策略共享探测前缀，观测加入误差和延迟。P 只验保持，I 另验释放。可比较真值与观测、穿入量、相位和到达时刻。load 表示载荷保护，unseated 为未满足就位，geometry 为几何失败。

需要早期 T06–T09 时，在装配编辑器选「文件 → 早期课题」。历史界面操作见第 2–6 页。

## 实验中心 · S 曲面恒力与采样

```bash
./run_assembly.sh --study surface
```

![正弦表面法向跟踪](assets/assembly_surface.png)

S 采用原正弦表面的法向动力学。横向与高度扰动分开，方向编号还决定相位和误差符号。默认目标 3 N、波幅 3 mm。vision、current、filtered、recover 分别比较视觉、瞬时读数、平滑读数和往返扫描。可查覆盖率、失接时间、RMSE、弧长、表面高度与法向力。它只有一个法向载荷通道。

### 自建实验的观测时钟

自建实验中，采样和时延按 ms 输入，采样安排到相应时刻或其后的第一个物理步。记录采样和计划到达时刻，实际使用要等到物理时钟达到该时刻。力可设三轴偏置，力与力矩可各设标准差。断采期间允许已采样的帧到达。读数过期后 obs 列为空值 NaN。

沿轴修正仅用于伺服测量件。修正速度等于增益乘以已到达的轴向力减去带符号目标后的差，积分成目标位置增量。失去观测时保持增量，释放后停止修正。请按接触方向设符号，先用小增益、短行程并设保护阈值。RMSE 用启用修正期间的真值计算。

## 实验中心 · 归档、复算与排查

### 命令与路径

```bash
./run_assembly.sh --center
./run_assembly.sh --demo drop --study scene --part 2 --vary-part 2
ls -dt outputs/assembly/studies/*/ | head
```

每次独立创建 outputs/assembly/studies/ 下的批次目录。把终端打印的目录传给 --review，或点「打开记录」选 report.json。打开记录会恢复当时的初始装配与参数。「恢复当前装配和默认参数」取回编辑器输入。示例 JSON 中的字段可独立覆盖默认参数。自建和几何方案的测量件用 --part，扫描对象用 --vary-part，均从 1 起。

| 文件 | 检查内容 |
|---|---|
| scene.json、study.json | 嵌入式装配及运行条件，文件内工件索引从 0 起 |
| report.json | 已完成标记、版本、输入摘要、指标、事件与归档文件校验 |
| summary.csv | 各组指标。重复运行按 seed 区分 |
| trial_序号.csv / .npz | 动态实验逐时刻通道、广义位置或原实验轨迹 |
| 决策与预测文件 | D05 决策表、FastTrack 决策、P0 原始分支、预测误差等 |
| error.log | 后台失败的错误信息，未完成批次不生成完整报告 |

### 排查

缺少 D04 数据时核对第 102 页历史路径。P0 配对需要原 active.npz，敏感性还需对应边界档案。FastTrack 需历史时延记录。重开失败时保留原件，检查是否缺文件或 CSV 被表格工具改写。ZIP 解压后再打开，需使用兼容的项目程序和研究模型。输入摘要用于追踪，不打包代码或全部拟合数据。

```bash
export QT_QPA_PLATFORM=offscreen MUJOCO_GL=egl VIEWER_GUI_TEST=1
.venv/bin/python -m unittest discover -s tests -p 'test_assembly*.py'
.venv/bin/python docs/build_manual.py
```

通用部分是刚体接触仿真，结果受材料、接触模型、数值步长及观测假设影响。开发实验不构成正式留出或设备验收。

## 实验中心 · 六自由度探触纠偏

2026-12-26　选择「V7 · 六自由度探触纠偏」再点「运行实验」。固定使用 D 件 STL 顶面拉伸碰撞体和 V2 夹具，编辑器草稿不会被替换。F1 打开本页。

```bash
./run_assembly.sh --center
./run_assembly.sh --study sixd
```

![横向轨迹对比](assets/assembly_sixd.png)

偏移方向选 ±X、±Y，距离 0–6 mm。横滚、俯仰各 ±2°，视觉偏航 ±10°，加残差后总偏航 ±12°。摩擦 0–1，接触常数 1–10 ms。默认 +X 5 mm，六轴力矩横移 −4 mm。将偏移改为 3 mm，选择「保留首触」，对比「六轴力矩」的 X 位置。用事件跳转触发和分支。空格播放。

控制周期 10 ms。释放测力默认 1 ms，旧记录 10 ms。有载帧仅计最后五帧。零帧仍可使用早 50 ms 的触发读数。load 为过载，rim 为未留足 0.1 mm，unsupported 为底板承载不足。未显示释放时先查停止原因。复查已归档两轮需保留 outputs/assembly/studies 原目录。下列命令依次按原 10 ms 重跑新批、核验原批。

```bash
.venv/bin/python -m experiments.v70_sixd
.venv/bin/python -m experiments.v70_sixd_audit
```

归档索引见 docs/V70/work/sixd。用 ./run_assembly.sh --review 后接单个实验目录回放。仅用于离线诊断。

## 实验中心 · 斜向联合筛选

2026-12-26　实验中心选「V7 · 斜向联合筛选」。先选场景编号与对照组，再点运行。F1 回到本页。

```bash
./run_assembly.sh --center
./run_assembly.sh --study joint
```

![联合筛选回放](assets/assembly_joint.png)

0–47 每相邻偶数与奇数共用初姿和视觉误差，奇数有力觉噪声和漂移。编号 0 选 V7 行，用 X 位置对比 B4-A。编号 9 原四法的 V7 无候选，换「补充对照」查看连续平移。空格播放，事件可定位探触与分支。固定使用 D 件，编辑器草稿不参与。

rim 表示槽壁余量不足。no_candidate 表示无合格动作，outside 表示模型外，均计失败。表中最差余量按离散假设计算。对照组仅用于开发。结果目录和重放示例见 docs/V70/work/joint/README.md。

```bash
.venv/bin/python -m experiments.v70_joint
.venv/bin/python -m experiments.v70_joint --extra
```

两条命令分别产生原四法与补充对照的批目录。请保留目录内的 folders.txt 和对应 studies 原始记录。

## 实验中心 · 柱高与连续误差

2026-12-26　实验中心选「V7 · 柱高与连续误差」，F1 打开本页。固定 D 件与 V2。选择编号、柱高和进给，再点运行。编辑器草稿保留。

```bash
./run_assembly.sh --center
./run_assembly.sh --study height
```

![柱高与调平回放](assets/assembly_height.png)

编号 0–15 为水平初姿。编号 16–31 带倾角并追加槽口检查。20 mm 可选分段进给，30 和 40 mm 用原轨迹。编号 16、30 mm，分别保留倾角和参考调平，比较释放后的底板支承和合力。选行、切换通道、用事件跳转，空格播放。

横向力释放检查默认关闭。开启后若 10 ms 块的横向力超额中位数超过 0.2 N，重新保持。编号 27、40 mm 调平后对比开关。timeout 仍为失败。槽、柱法向力只供复核。无候选或探触过载时不会插入。

```bash
.venv/bin/python -m experiments.v70_height
.venv/bin/python -m experiments.v70_height --staged
.venv/bin/python -m experiments.v70_height --fresh
.venv/bin/python -m experiments.v70_height --flat
.venv/bin/python -m experiments.v70_height --lateral
```

依次为原批、20 mm 分段、倾斜新起点、调平及横向力检查。每批生成独立目录。复核与限制见 docs/V70/work/height/README.md。

## V7 D11 · 连续覆盖与动作账本

2026-12-26　命令行复核，项目根目录执行。使用已有调平汇总表，无需启动图形界面。

```bash
.venv/bin/python -m experiments.v70_continuous
.venv/bin/python -m unittest discover -s tests -p 'test_v70_continuous.py' -v
```

打开 docs/V70/work/continuous/ledger.csv，筛选编号 25、柱高 30 或 40 mm。legacy_worst 是旧值，legacy_bound 是当前连续界，legacy_target 仅用于事后检查。C 为空表示无可保证目标。5 mm 档覆盖 48 条，合格 0 条。若缺少原表，检查 docs/V70/work/height/flat/summary.csv。重算会覆盖同名账本。

## V7 D12 · 接触判向与边界试验

2026-12-26，项目根目录，命令行。F1 可读本页，无需打开窗口或连接设备。

```bash
.venv/bin/python -m experiments.v70_signature
.venv/bin/python -m experiments.v70_confusion
.venv/bin/python -m unittest discover -s tests -p 'test_v70_signature.py'
```

输出位于 docs/V70/work/signature/。windows.csv 每行对应一条物理前缀。observed 为事后接触标签，error_deg 为空表示未判向。confusion.csv 中 TP、FP、FN、TN 依次为预测通过且成功、误放、漏判、预测失败且失败。exit 单列，不并入误判率。复核会读取并核验 49 份原始轨迹。

### 在六自由度平台重新试验

```bash
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 .venv/bin/python -m experiments.v70_boundary
.venv/bin/python -m experiments.v70_confusion
```

将覆盖 angles.csv、pressure.csv、trace_*.npz 和混淆表，建议在副本执行。预期 210 条目标及 12 条重复。先查 fork 和 prefix，再看释放步 release、峰值与末态。相同前缀或重播不符时程序报错。此处使用真值设定边界试验目标，只用于物理诊断。

## V7 D13 · 中性动作库与传感消融

2026-12-26，项目目录命令行。在六自由度平台复验 16 个起点、三档柱高。已有完整记录时直接核对。

```bash
.venv/bin/python -m experiments.v70_ablation_audit
.venv/bin/python -m unittest discover -s tests -p 'test_v70_ablation.py'
```

docs/V70/work/ablation/ 包含 results.csv、pairs.csv、coverage.csv 和 48 份 p编号_h柱高.npz。核查 163 个执行分支、48 个新帧覆盖及 4 项测试。配对 delta 为完整方法成功指示减对照。退出记失败。真实传感标定未完成。

### 从头运行

```bash
OPENBLAS_NUM_THREADS=1 .venv/bin/python -m experiments.v70_ablation --workers 6
.venv/bin/python -m experiments.v70_ablation_audit
```

在副本执行，原始轨迹及表格会被替换。首个过载或释放时刻不一致时检查版本和噪声种子。核对 35 号 20 mm 柱，取 prefix 拼接 a268 与 a1254，分别观察合成新帧与原视觉目标。未连接相机和机械臂。

## V7 D14 · 分区与计算成本

2026-12-26，项目根目录。只查计划使用第一行。第二行会额外重跑 10 个开发回合并覆盖计时结果。

```bash
.venv/bin/python -m experiments.v70_readiness
OPENBLAS_NUM_THREADS=1 .venv/bin/python -m experiments.v70_readiness --cost
.venv/bin/python -m unittest discover -s tests -p 'test_v70_readiness.py'
```

docs/V70/work/readiness/ 中 inventory.json 记录清单摘要，decision.csv 与 cost.csv 分开保存选择和整回合用时。预期 192 个逻辑父编号，物理指派为 0。现场实测与封存均未完成。

### 对将来的独立副本做检查

先另存 simulation_slots.jsonl 和生成的 lineage_template.csv。前者按父编号填物理输入，后者补完整来源及独立标定行。假设两份副本位于项目目录，执行

```bash
.venv/bin/python -m experiments.v70_readiness --manifest slots.jsonl --binding sources.csv
```

当前空表应被拒绝。来源相交时先复查原始登记。通过检查仅说明所填标识一致，不会冻结或执行留出。

## V7 D15 · 无发令回放与独立评分

2026-12-26，命令行，仅模拟观测。项目目录执行

```bash
.venv/bin/python -m experiments.v70_shadow
.venv/bin/python -m unittest discover -s tests -p 'test_v70_shadow.py'
.venv/bin/python -m unittest discover -s tests -p 'test_v70_endpoint.py'
```

docs/V70/work/shadow/ 下 inputs.jsonl 与 events.csv 按行对应。48 条原始输入中 30 个候选、18 次无解，480 个故障均拒绝。按 tick 和 digest 定位，逐行摘要不含换行。若候选或拒绝原因不同，检查 D13 记录和软件版本。

### 独立验收

按 replacement.md 核对测量来源。将 limits_template.json 与 truth_template.json 另存为项目目录 limits.json 与 truth.json，限值和独立读数需有依据。执行

```bash
.venv/bin/python -m experiments.v70_endpoint limits.json truth.json
```

空模板缺启动标志会报错。已启动缺测记 0，未启动为空，完整通过才记 1。工具不核实原始测量真伪。未完成现场准入。

### 桌面环境回归

```bash
VIEWER_GUI_TEST=1 OPENBLAS_NUM_THREADS=1 .venv/bin/python -m unittest discover -s tests
```

## V7 · 连续动作复算与开发图表

2026-12-26，D16 实测前的离线分析。项目目录执行

```bash
OPENBLAS_NUM_THREADS=1 .venv/bin/python -m experiments.v70_projection
OPENBLAS_NUM_THREADS=1 .venv/bin/python -m experiments.v70_certificate
.venv/bin/python -m experiments.v70_figures
.venv/bin/python -m unittest discover -s tests -p 'test_v70_projection.py'
```

输出在 docs/V70/work/diagnosis/。refinement.csv 保留 48 条开发条件。exits.csv 中 7 条受孔柱限制，11 条受联合约束限制。upper.csv 有 4338 个区间上界，最高约 −0.071 mm。比较门槛为 0.1 mm。上界未能排除时须保留未知。

comparison.png 和 comparison.pdf 由 D13 表与 35 号记录生成。先检查两条轨迹摘要。制图需要 Noto Sans CJK 或文泉驿微米黑。更换字体后检查 PDF 中文。methods.md 为开发方法稿。该操作不修改任何现场计量或正式留出。

## 硬件通信 · 四台设备只读检查

2026-12-27，四台设备均有真实反馈。D435i 的彩色、深度流通过，IMU 连续采样受 Linux IIO 权限限制。本次未申请控制权、使能、运动、清零或保存图像。

### 查看公开记录

从 doosan_contact_learning 目录运行。第一条查看报告，第二条从脱敏日志提取各项结果。

```bash
cat docs/evidence/connectivity/20261227.md
grep -E 'communication OK|FAILED' docs/evidence/connectivity/20261227_public.txt
```

| 设备 | 现场连接 | 复测结果 |
| --- | --- | --- |
| Doosan M0609 | 有线 DRFL | 23 组关节角，SAFE_OFF 和 MANUAL |
| XJC 六维力 | FTDI，ttyUSB1 | 功能码 04，12 帧通过 CRC 校验 |
| 因时夹爪 | CH341，ttyUSB0 | 两条读指令校验通过，故障码 0 |
| D435i | USB 3.2 | 彩色 35、深度 33 个不同帧号 |
| D435i 惯性模块 | Linux IIO | 启动被拒，未验证连续采样 |

### 实验台复测

以下命令限原实验台，使用装有 pyrealsense2 和 NumPy 的 py310 环境。本地检查脚本与 doosan_cpp/build 下的 doosan_info、doosan_joints、xjc_force 需已就绪。公开记录省略设备标识和内网地址，查阅报告无需接入硬件。

```bash
lsusb -t
ls -l /dev/serial/by-id/
timeout -k 3s 35s python -Bu tools/check_connections.py
```

两串口均为 115200 8N1、地址 1。重插后按转接器标识核对用途。相机使用 SDK 设备序列号。完整复测退出码为 1，仅 IMU 失败。出现 Permission denied 时检查 udev 规则和 IIO 节点权限。

### 读数限制

XJC 的 Fz 原始值约 −167.1，需核对负载、零点和标定。夹爪开口值 1003 略超标称上限 1000，不能当作毫米数。控制器伺服关闭。此次仅核查通信，未验证动作或力控。

## Windows 工作副本核对

2026-12-28 在 Doosan_contact 根目录建立 Git 关联。稀疏检出只包含 doosan_contact_learning。旁边的 doosan_vf_admittance 是旧副本。

### PowerShell 本机检查

在 doosan_contact_learning 打开 PowerShell。本机已将 Visual Studio 2019 内置 Git 加入用户 PATH，并在仓库本地配置 `user.name`、`user.email` 与 `core.quotepath=false`（新开终端可直接运行 `git`）。

```powershell
git remote -v
git sparse-checkout list
git status -sb
git diff --stat
```

origin 应指向 https://github.com/Dextor99/doosan_vf_admittance.git，分支显示 main...origin/main，范围为 /doosan_contact_learning/。配置保存在上级 .git。以下命令联网核对远程分支。

```powershell
git ls-remote origin refs/heads/main
git rev-parse HEAD
```

哈希一致仍可能有未提交文件。提交前单独审查标定数据、通信原始记录和公开脱敏文件，避免全量暂存。若用户环境变量 `HOME` 指向离线路径，使用 `git config --local` 维护本仓库配置。

## Windows 离线启动

2026-12-28 在 doosan_contact_learning 打开 PowerShell。本机已用 PY10 的 Python 3.10.15 建好独立环境，VS Code 选择 .venv-win 下的 Scripts/python.exe。仅在环境缺失时执行前两行。

```powershell
D:\miniconda3\envs\PY10\python.exe -m venv .venv-win
.\.venv-win\Scripts\python.exe -m pip install -r requirements-windows.txt
.\run_windows.cmd pip check
.\run_windows.cmd assembly_lab
.\run_windows.cmd viewer
```

关闭一个窗口后再打开另一个。装配工作台选择夹持示例，点击运行可看接触力曲线。离线核对可直接导出 0.5 秒的 1001 个采样点与截图。

```powershell
.\run_windows.cmd assembly_lab --time 0.5 --csv .tmp/win.csv --snapshot .tmp/win.png
```

![Windows 装配工作台](assets/windows_assembly.png)

若文字空白，检查终端是否设置了 QT_QPA_PLATFORM=offscreen。Windows 使用原生 Qt。实机串口和机械臂驱动仍依赖 Linux。

## Windows 论文复核

在项目目录运行。第一行只读 FINAL 汇总并在内存重跑六个 PG-3T 初姿。第二行运行论文和主项目测试。第三行重新生成本手册。

```powershell
.\run_windows.cmd tools.check_paper_replay
.\run_windows.cmd pytest Gemini/sprint1/tests tests -q --tb=short
.\run_windows.cmd docs.build_manual
```

Gemini/sprint1/results/FINAL/summary.csv 的 B 组每法 192 个初姿。按落座、无侧载落座、严格余量达标、过载的顺序，PG-3T 为 188/167/104/4，固定盲探为 189/163/85/3。

每个模式取首例。changed 列出决策和四项判定差异，exact trajectory 表示轨迹哈希是否一致。抽检不能替代全量复现。原始数据和严格验收条件均保留。

![Windows 接触仿真工作台](assets/windows_viewer.png)

工作台按 F1 阅读当前手册。历史 Linux 命令里的 .venv/bin/python -m 可替换为 .\run_windows.cmd，仅适用于跨平台离线模块。

## W2 · 历史归档与 STEP

在 doosan_contact_learning 目录使用 PowerShell。第 135 页的主环境和 CadQuery 独立安装，避免两个环境的 NumPy 版本互相覆盖。本机已建好。仅在缺少 STEP 环境时执行前两行。

```
D:\miniconda3\envs\PY10\python.exe -m venv .tmp\cad-win
.\.tmp\cad-win\Scripts\python.exe -m pip install -r requirements-windows-cad.txt
.\.tmp\cad-win\Scripts\python.exe -m pip check
.\run_windows.cmd pytest tests/test_assembly_lab.py -k step_import -q
```

STEP 参考件应恢复为 62 × 86 × 40 mm，仿真质量约 0.328 kg。若出现 WinError 193，核对是否误用了 Linux 的 bin/python。

### 离线回归和差异诊断

```
.\run_windows.cmd pytest tests Gemini/sprint1/tests -q --tb=short
.\run_windows.cmd pytest tests/test_windows_portability.py -q
.\run_windows.cmd tools.windows_history
.\run_windows.cmd tools.windows_archive
```

历史诊断依赖原工作站迁移的 outputs 目录。若缺少 calibration_data、action_domain 或 yaw_sequence 原始记录，须找回对应归档。不要新建同名空文件或改写哈希。

T24 和 R2 只对已固定文件摘要的历史计划核对水平坐标，最多允许相差两个浮点间隔。深度、种子、分组、数据角色和原始摘要仍逐项核对。此处理不适用于新实验。

原始回归保留 Linux 的精确比较。另查 outputs/windows_archive_audit 下的 history.json 和 replay.csv，分别记录历史数值偏差和冻结观测决策。两项诊断不替代严格回归。

## W3 · 论文留出集全量复算

FINAL 的 B 组含 192 个初姿，每例独立执行五个方法，共 960 条轨迹。使用项目根目录的 PowerShell。下列首行新建一批，第二行只用于意外中断后续跑，同一批使用相同名称。

```
.\run_windows.cmd tools.windows_final --name windows_final_new --workers 4
.\run_windows.cmd tools.windows_final --name windows_final_new --resume
```

每个初姿完成后先写临时文件再改名。续跑只补缺失初姿，并核对环境和源文件记录。变更依赖或代码后另起新名称。不要并发写同一个目录。

### 已有数据复查

```
.\run_windows.cmd tools.windows_final --name windows_final_20261228 --audit-only
```

复查重建公共前缀和噪声，逐条回放决策，复算各终点，对判定有差异的分支再积分一次。会刷新本机 audit 子目录和回放计时。Linux 原始结果和已完成的原始 JSON 保留。

在 outputs/windows_final_20261228/audit 查看 totals.csv、paired.csv、differences.csv 和 metrics.json。若出现判定或分级差异，另有 repeated.csv。先按 case 和 method 定位对应行，再比较余量、侧载、峰值力和释放步。

归档回放与新轨迹分开报告。摘要一致性、分级、终点与统计结果是不同的检查项。正式结果及差异说明见 docs/windows_reproduction/README.md。该流程不连接硬件。

## B3 手眼标定离线复核

### 查看归档

从主项目根目录打开 PowerShell。以下命令只读，不连接相机或控制器。

```powershell
$a = 'Gemini/sprint2/results/B3/handeye'
Get-Content "$a/REPORT.md" -Encoding UTF8
Import-Csv "$a/comparison.csv" | Format-Table
```

calibration.json 保存两套内参和八组相机到末端的矩阵，平移单位为毫米。index_map.csv 对照原编号与 V2 编号。V2_lza2 是现场定性验证采用的候选。

### 用本机原始数据复算

在含 OpenCV、NumPy 和 SciPy 的 PY10 环境中执行。输入目录应含原始 30 张图片和 record.json。仅有公开归档时可直接查看上面的比较表。

```powershell
$root = 'Camera_calibrate/Camera_calibrate/record/eye_in_hand'
$d = "$root/eye_in_hand_1229_wjc_1280_720"
python -B "$a/replay.py" $d
```

检查输出的 16 行数据。V2_lza2 在全部 30 帧上的三维和 XY 角点均方根偏差分别约 1.456 和 0.537 mm。若图片或角点检查失败，按报错编号核对文件、分辨率与棋盘方向。

这些指标衡量同一棋盘角点跨姿态的一致性。绝对定位误差、TCP 与法兰关系、显示像素到深度图的映射仍需独立核实。
