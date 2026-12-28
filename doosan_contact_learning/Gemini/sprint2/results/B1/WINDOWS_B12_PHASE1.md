# S2-B1.2 Windows 阶段 1 离线验收记录

2026-12-28 · 提交前基线 `13653c5` · [执行计划 §0、§1、§4](../../../CODEX_EXECUTION_PLAN_SPRINT2_HARDWARE.md)

**请 Gemini 验收 Windows 驱动与离线测试。现场只读体检尚未执行，阶段 1 仍有待核项。** 按本轮指令在离线测试后停止。未连接设备、申请控制权、上伺服、运动、写入 XJC 或操作夹爪。未启动 B2/B3。保留 [B1 原报告](REPORT.md) 的证据边界。

## 可复核结果

Windows x64，Python 3.10.15，NumPy 1.26.4，MuJoCo 3.3.7，SciPy 1.15.3。硬件依赖单列 pyserial 3.5，使用 `--no-deps` 安装，`pip check` 通过。

| [测试日志](windows_offline_tests.log) | 通过数 | 证据范围 |
|---|---:|---|
| test_b1 | 16 | 原有 B1 算法与数据校验 |
| test_b1_tare | 8 | 原有清零逻辑的离线测试，无设备写入 |
| test_b12 | 18 | 路径、确认次序、中断、回停、拟合及模拟采样导出 |
| test_windows_b12 | 11 | DLL 符号隔离、模拟串口、参数拒绝与故障拦截 |
| 合计 | **53/53** | 无跳过 |

- [DRFL 封装](../../src/b12_arm_win.cpp) 已用本地 Windows SDK 编译并离线加载。默认 DLL 不导出控制权、使能、运动和停止指令。运动版仅普通申请控制权，慢停与快停分支独立。上伺服需额外授权和交互确认，拒绝 VD_STO。看门狗与回停依赖有效反馈和控制权，不能保证断网、强杀进程或控制器异常时自动返回。
- [串口读取器](../../src/b1_xjc_win.py) 独占打开。XJC 限 FC04，因时夹爪限状态查询。指定的 Yinshi 示例在本机未找到，依据本地 Gripper.py 与连接检查代码实现，回复字段仍待现场核对。
- [采集程序](../../src/b12_run.py) 默认离线。标称关节角为 [90, 0, 90, 0, 90, −130]°。J4、J5 单轴 ±25°，换轴经停放位，2°/s、3°/s²。离线预览最大法兰位移 52.378 mm。假设法兰包络半径 170 mm 时工具点位移上界 125.968 mm。该示例不能证明现场净空，也不能用作实测接触力臂。
- [离线分析](../../src/b12_export.py) 用合成数据验证 10 姿态、7 训 3 留出、独立 60 s 悬空记录、1/10/25/50 帧残差范数 99.5% 界及四档预载反演。几何参数为条件假设。尚无本轮实测 Mx、拟合误差、噪声界或反演半径。B1.1 独立挂重验证仍待补。

## 离线复现

在 doosan_contact_learning 下使用 PowerShell。需要已有仿真环境、MSVC x64 和同级厂商 SDK。DLL、编译中间文件和原始数据仅留在本机 outputs/gemini_sprint2/B1/。

```powershell
$p = ".\.venv-win\Scripts\python.exe"
$s = ".\Gemini\sprint2\src"
& $p -B -m pip install --no-deps -r "$s\requirements-b1-win.txt"
& $p -B "$s\build_b12_win.py"
& $p -B "$s\run_offline_win.py"
& $p -B "$s\b12_run.py" --dry-run
```

## 请 Gemini 复核的待办

1. 上次移交控制权后发生 SAFE_OFF / VD_STO，原因未查明。先核对示教器报警、停机原因和移交时序。当前状态未知，不沿用旧确认。
2. 等待安排零运动体检。现场通过 ROBOT_HOST 环境变量提供地址，避免写入命令历史。使用 `--health` 核对 M0609 状态、关节角、10 s XJC 静态残差和夹爪状态。原模型仅适用于装配未变的初筛，禁止再次清零。另用 `--preview --tool-radius-mm <现场包络上界>` 核对实测起点和扫掠边界。
3. 实机回调、控制权移交、停止与回停行为均未经现场验证。阶段 2 必须另获现场明确确认。当前仅提供反馈帧、主机毫秒计时和控制器时间，B2 高精度计时与 servol 控制接口尚未交付。
