# outputs（精选结果快照）

本目录仅保留有代表性的关键输出，便于在 GitHub 上查阅；完整实验输出（约 5GB，包含 `.npy` / `.npz` 轨迹与逐样本数据）保留在本地，未纳入版本库。

筛选规则：
- 每个实验目录只保留**最新一次运行**（按时间戳目录名排序取最后一个）
- 保留核心元数据：`summary.json`、`config.json`、`manifest.json`、`notes.md`、`protocol.md`（≤ 50KB）
- 保留少量汇总 CSV（≤ 100KB，最多 6 个）
- 保留图表 PNG（≤ 300KB）
- `outputs/viewer/` 保留最近 6 张渲染图

如需重新运行实验生成完整输出，请参考项目根目录 `README.md` 与 `docs/operation_manual.md`。
