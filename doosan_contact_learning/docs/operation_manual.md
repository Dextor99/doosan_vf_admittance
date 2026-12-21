# Doosan 接触仿真操作手册

## 快速启动

**适用范围**　Ubuntu 桌面 · Python + MuJoCo · 已更新至 T20 · 2026-12-21

### 第一次打开

按 Ctrl + Alt + T 打开终端，复制下面两行。窗口出现后，按空格播放。想看圆销进入孔内，直接在顶部下拉框中选择「T08 同轴动态插入」。

```bash
cd /home/hzy/Code/Doosan/doosan_contact_learning
./run_viewer.sh
```

本机已配好项目虚拟环境，无需激活 Conda、启动 ROS 或连接机械臂。后面的命令都从这个项目目录执行。每开一个新终端，先执行上面的 cd 命令。

### 直接打开指定界面

| 想做什么 | 复制这一条命令 | 操作方式 |
| --- | --- | --- |
| T06 看空场位置跟随 | ./run_viewer.sh | 空格播放 |
| T07 手动试直孔碰撞 | ./run_viewer.sh --probe | 拖动滑块 |
| T08 看同轴动态插入 | ./run_viewer.sh --bore | 空格播放 |
| T09 看倒角接触 | ./run_viewer.sh --chamfer | 点深度预设 |

每次选一条命令即可。启动后终端会等待窗口关闭。需要并排比较时，可另开终端启动第二个窗口。用窗口右上角的关闭按钮退出。

### 下次在哪里查

在工作台按 F1 或点「手册 F1」直达当前模式。用左上角目录切换章节，点「复制启动命令」可连同项目路径一起复制。按 Esc 关闭手册。也可以用下方命令打开 PDF。

```bash
xdg-open docs/operation_manual.pdf
```

### 阅读顺序

第 2 页查鼠标、快捷键和读数。第 3 至 6 页分别演示 T06 至 T09。第 7 页查历史回放与截图，第 8 页查实验命令和数据，第 9 页排查常见问题。第 10 页查六维载荷，第 11 页查数值敏感性，第 12 页查固定导纳，第 13 页查闭环对照，第 14 页查快照恢复，第 15 页查动作分支，第 16 页查三路观测，第 17 页查时序验证，第 18 页查 T20，第 19 页查终深和历史测量。

## 通用操作与读数

### 鼠标和键盘速查

| 使用位置 | 操作 | 作用 |
| --- | --- | --- |
| 三维视图 | 按住左键拖动 | 旋转观察方向 |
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
