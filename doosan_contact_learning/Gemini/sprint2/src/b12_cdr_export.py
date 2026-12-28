"""Offline analysis for CDR sessions. No SDK, serial port or device calls."""
import argparse
import csv
import json
from pathlib import Path
import shutil
from tempfile import TemporaryDirectory

import numpy as np

from b1_xjc_win import AXES, LOCAL, OUT
from b1_analysis import prepare, rho
from b12_export import evaluate
from b12_run import OFFSETS, TRAIN, fk, posture

FIGURE = Path("figures/b1_ft_calibration.png")
ARTIFACTS = ("b1_gravity_model.json", "b1_gravity_poses.csv", "b1_noise_bounds.json")
LOADS = (.5, 2., 3.5, 5.)
HOME = np.array([90., 0., 90., 0., 90., 90.])
QUANTILES = ("p50", "p95", "p995", "max")


def check_baseline(d, park):
    """Same-cycle publication requires the new unloaded home, without an old bias model."""
    if not all((d/name).is_file() for name in
               ("health_complete", "cycle_complete", "static.npy", "static_joints.npy")):
        raise ValueError("missing completed home baseline or cycle")
    if np.max(abs(park-HOME)) > .1:
        raise ValueError("park outside approved home")
    joints = np.load(d/"static_joints.npy", allow_pickle=False)
    if (joints.dtype.kind not in "fiu" or joints.ndim != 2 or joints.shape[1] != 7
            or len(joints) < 2 or not np.isfinite(joints).all()):
        raise ValueError("invalid home joint record")
    t, angles = joints[:, 0], joints[:, 1:]
    gaps = np.diff(t)
    if (not 0 <= t[0] <= .5 or t[-1] < 10 or np.any(gaps <= 0) or gaps.max() > .5
            or np.max(abs(angles-HOME)) > .1 or np.max(np.ptp(angles, axis=0)) > .05):
        raise ValueError("incomplete or moving home joint checks")
    data = np.load(d/"static.npy", allow_pickle=False)
    if data.dtype.kind not in "fiu":
        raise ValueError("bad numerical home record")
    orientation = prepare(data, 10.)
    delta = fk(park)[1].inv()*orientation
    if data[0, 0] < 0 or np.degrees(delta.magnitude()).max() > 1.:
        raise ValueError("home orientation mismatch")
    wrench = data[:, 1:7]
    peak = np.max(abs(wrench), axis=0)
    sd = wrench.std(0, ddof=1)
    limits = np.array([.5]*3 + [.05]*3)
    if np.any(peak > limits) or np.any(sd > limits):
        raise ValueError("post-tare home sample out of limits")
    return dict(n=len(data), seconds=float(data[-1, 0]), mean=wrench.mean(0).tolist(),
                sd=sd.tolist(), max_abs=peak.tolist(), joint_checks=len(t),
                max_joint_gap_s=float(gaps.max()), joint_span_deg=np.ptp(angles, axis=0).tolist())


def load_session(d, *, require_cycle=False):
    """Validate discrete joint checks without fabricating continuous telemetry."""
    if not all((d/name).is_file() for name in ("poses_complete", "hover_complete")):
        raise ValueError("incomplete CDR session")

    def read(name):
        x = np.load(d/(name+".npy"), allow_pickle=False)
        if x.dtype.kind not in "fiu" or not np.isfinite(x).all():
            raise ValueError("bad numerical record")
        return x.astype(float, copy=False)

    park, hover, height = map(read, ("park", "hover_joints", "height_mm"))
    if park.shape != (6,) or hover.shape != (6,) or height.ndim:
        raise ValueError("missing park, hover or TCP height")
    checks = read("checks")
    if (checks.ndim != 2 or checks.shape[1] != 8 or np.any(checks[:, 1] < 0)
            or set(checks[:, 0]) != set(range(-1, 11))):
        raise ValueError("missing or invalid joint checks")
    if checks[checks[:, 0] != 10][-1, 0] != -1:
        raise ValueError("missing final return")
    targets = [posture(park, offset) for offset in OFFSETS] + [hover]
    for i, expected in enumerate(targets + [park]):
        rows = checks[checks[:, 0] == (i if i < 11 else -1)]
        if np.max(abs(rows[:, 2:]-expected)) > .1:
            raise ValueError("out-of-tolerance joint check")
    t = checks[checks[:, 0] == 10, 1]
    if (t[0] > .25 or t[-1] < 60 or np.any(np.diff(t) <= 0)
            or np.max(np.diff(t)) > 2.):
        raise ValueError("incomplete hover checks")

    blocks = [read(f"pose{i}") for i in range(10)]
    noise = read("noise")
    for i, block in enumerate(blocks + [noise]):
        measured = prepare(block, 60. if i == 10 else 2.)
        delta = fk(targets[i])[1].inv()*measured
        if block[0, 0] < 0 or np.degrees(delta.magnitude()).max() > 1.:
            raise ValueError("orientation differs from FK schedule")
    summary = dict(park_deg=park.tolist(), hover_tcp_height_mm=height.item(),
                   hover_checks=len(t), max_hover_gap_s=float(np.diff(t).max()),
                   evidence="Discrete joint samples and nominal flange FK. "
                            "No continuous controller-state or velocity trace.")
    if require_cycle or (d/"cycle_complete").is_file():
        summary["home_static"] = check_baseline(d, park)
    return blocks, noise, summary


def geometry_bounds(result, geometry):
    if geometry is not None:
        z, radius, dz, mu = geometry
        result["geometry"] = dict(z_mm=z, radius_mm=radius, dz_mm=dz, mu=mu)
        result["geometry_status"] = "Operator-supplied geometry and friction assumptions"
    for row in result["windows"].values():
        row.pop("illustrative_170mm_rho_mm", None)
        if geometry is not None:
            row["rho_mm"] = {str(load): rho(load, row["eps_f_N"], row["eps_tau_Nm"],
                                             z, radius, dz, mu) for load in LOADS}


def report(model, result):
    def fmt(x):
        return "未定义" if x is None else f"{x:.6g}"

    def six_rows(keys):
        for i, axis in enumerate(AXES):
            unit = "N" if i < 3 else "N·m"
            text.append("|" + "|".join([f"{axis} ({unit})", *(fmt(col[i]) for col in keys)]) + "|")

    text = [
        "## B1.2 夹具重力标定与悬空噪声",
        "",
        model["source"],
        "",
        "法兰姿态按 M0609 标称运动学及关节抽样计算，安装旋转假设为单位四元数。"
        "关节抽查不能证明连续静止或伺服状态。B1.1 独立挂重增益验证仍待补。",
    ]
    checks = model["checks"]
    home = checks.get("home_static")
    if home:
        text += [
            "", "### 同周期清零后静态检查", "",
            f"实测停放角（°）为 [{', '.join(map(fmt, checks['park_deg']))}]。"
            f"原始六轴读数共 {home['n']} 帧，持续 {fmt(home['seconds'])} s。"
            "各轴绝对值峰值与样本标准差均符合 0.5 N 和 0.05 N·m 限值。未扣除历史偏置。"
            f"关节抽查 {home['joint_checks']} 次，最大间隔 {fmt(home['max_joint_gap_s'])} s，"
            f"最大单轴跨度 {fmt(max(home['joint_span_deg']))}°。", "",
            "|通道|均值|样本标准差|绝对值峰值|", "|---|---:|---:|---:|",
        ]
        six_rows([home[key] for key in ("mean", "sd", "max_abs")])
    text += [
        "", "### 重力模型与留出验证", "",
        f"7 个训练姿态拟合 10 个参数，另留出 3 个姿态。等效质量 {fmt(model['equivalent_mass_kg'])} kg，"
        f"带符号质量 {fmt(model['parameters']['signed_mass'])} kg。传感器坐标系下质心（mm）"
        f"为 [{', '.join(map(fmt, model['center_mm']))}]。", "",
        f"Mx 极差 {fmt(model['mx_range_Nm'])} N·m，姿态均值与预测值的相关系数 "
        f"{fmt(model['mx_prediction_correlation'])}。通过姿态响应检查（极差 ≥ 0.01 N·m，相关系数 ≥ 0.8）。",
        "", "|通道|训练 RMSE|训练最大绝对误差|留出 RMSE|留出最大绝对误差|",
        "|---|---:|---:|---:|---:|",
    ]
    six_rows([model[g][k] for g in ("train", "held_out") for k in ("rmse", "max_abs")])
    g = result["geometry"]
    status = "G4 假设示例，现场几何未提供" if "G4" in result["geometry_status"] else "现场提供的几何与摩擦参数"
    text += [
        "", "### 悬空残差、慢漂与滑窗统计", "",
        f"TCP 高度 {fmt(checks['hover_tcp_height_mm'])} mm，关节抽查 {checks['hover_checks']} 次，"
        f"最大抽查间隔 {fmt(checks['max_hover_gap_s'])} s。"
        f"悬空记录 {result['n']} 帧，时长 {fmt(result['seconds'])} s，均频 {fmt(result['Hz'])} Hz，"
        f"间隔标准差 {fmt(result['jitter_sd_ms'])} ms。帧间隔 P50 / P95 / P99.5 / Max（ms）为 "
        + " / ".join(fmt(result["interval_ms"][k]) for k in QUANTILES) + "。", "",
        "|通道|残差均值|标准差|一阶自相关|末 5 s 与首 5 s 均值之差|线性漂移率（每分钟）|",
        "|---|---:|---:|---:|---:|---:|",
    ]
    six_rows([result[key] for key in ("mean_residual", "axis_sd", "acf1",
                                      "drift_last5_minus_first5", "slope_per_minute")])
    text += [
        "", "各重叠窗口先求重力补偿残差的向量均值，再计算范数分位数，保留均值偏差。", "",
        "|帧数|窗口数|平均跨度 (ms)|范数|P50|P95|P99.5|Max|",
        "|---:|---:|---:|---|---:|---:|---:|---:|",
    ]
    for k, row in result["windows"].items():
        for label, key in (("力 (N)", "force_N"), ("力矩 (N·m)", "moment_Nm")):
            text.append("|" + "|".join([k, str(row["n"]), fmt(row["mean_span_ms"]), label,
                                        *(fmt(row[key][p]) for p in QUANTILES)]) + "|")
    text += [
        "", "### 经验噪声界与条件反演半径", "",
        f"定理 1b 采用{status}。z = {g['z_mm']:g} mm，R = {g['radius_mm']:g} mm，"
        f"δz = {g['dz_mm']:g} mm，μ = {g['mu']:g}。预载不超过力界时不报告有限反演半径。",
        "",
        "|帧数|εf (N)|ετ (N·m)|0.5 N 下 ρ (mm)|2 N 下 ρ (mm)|3.5 N 下 ρ (mm)|5 N 下 ρ (mm)|",
        "|---:|---:|---:|---:|---:|---:|---:|",
    ]
    for k, row in result["windows"].items():
        values = [row["eps_f_N"], row["eps_tau_Nm"], *(row["rho_mm"][str(v)] for v in LOADS)]
        text.append("|" + "|".join([k, *map(fmt, values)]) + "|")
    text.extend(["", f"![Mx、拟合误差、经验噪声界与条件反演半径]({FIGURE.as_posix()})", ""])
    return "\n".join(text)


def draw(path, model, y, residual, result):
    from matplotlib.figure import Figure
    fig = Figure(figsize=(13, 7.3), layout="constrained")
    (ax, bx, cx), (dx1, ex, fx) = fig.subplots(2, 3, gridspec_kw={"width_ratios": [1.4, 1, 1]})
    verified = model["field_marker"] and "home_static" in model["checks"]
    fig.suptitle("B1.2   /   Gravity compensation" + ("" if verified else "   ·   Unverified input"))
    ids = np.arange(1, 11)
    ax.plot(ids, y[:, 3]-residual[:, 3], color="#59687d", label="Model")
    ax.set(title="Mx by pose", xlabel="Pose", ylabel="N m", xticks=ids)
    for mask, group, label, color, dx in ((TRAIN, "train", "Train", "#007971", -.17),
                                           (~TRAIN, "held_out", "Holdout", "#c25325", .17)):
        ax.scatter(ids[mask], y[mask, 3], label=label, color=color, zorder=3)
        for axis, index, title, unit in ((bx, 0, "Force RMSE", "N"), (cx, 3, "Moment RMSE", "N m")):
            axis.bar(np.arange(3)+dx, model[group]["rmse"][index:index+3], .32, color=color)
            axis.set(title=title, ylabel=unit, xticks=np.arange(3), xticklabels=AXES[index:index+3])
    windows = result["windows"]
    x = np.arange(len(windows))
    for key, axis, title, unit in (("force_N", ex, "Force norm", "N"),
                                   ("moment_Nm", fx, "Moment norm", "N m")):
        for p, label, color in (("p95", "P95", "#007971"), ("p995", "P99.5", "#c25325")):
            axis.plot(x, [r[key][p] for r in windows.values()], "o-", label=label, color=color)
        axis.set(title=title, xlabel="Window (frames)", ylabel=unit, xticks=x, xticklabels=list(windows))
        axis.legend(frameon=False, fontsize=8)
    for load, color in zip(LOADS, ("#c25325", "#007971", "#4d6598", "#8d6398")):
        dx1.plot(x, [r["rho_mm"][str(load)] for r in windows.values()], "o-",
                 label=f"{load:g} N", color=color)
    geometry = "G4 example" if "G4" in result["geometry_status"] else "supplied geometry"
    dx1.set(title=f"Conditional radius ({geometry})", xlabel="Window (frames)", ylabel="mm",
            xticks=x, xticklabels=list(windows))
    dx1.legend(frameon=False, ncol=2, fontsize=8)
    for axis in fig.axes:
        axis.set_axisbelow(True)
        axis.grid(axis="y", alpha=.2)
        axis.spines[["right", "top"]].set_visible(False)
    ax.legend(frameon=False, ncol=3, fontsize=8, loc="upper center", bbox_to_anchor=(.5, -.18))
    path.parent.mkdir(exist_ok=True)
    fig.savefig(path, dpi=160)


def export(session, geometry=None, *, publish=False):
    d = Path(session).resolve()
    if d.parent != LOCAL.resolve() or not d.name.startswith("b12_"):
        raise ValueError("expected a local B1.2 session")
    field = (d/"cdr_live").is_file()
    if publish and not field:
        raise ValueError("field marker required for publication")
    blocks, block, checks = load_session(d, require_cycle=publish)
    model, q, y, residual, result, _ = evaluate(blocks, block)
    source = ("现场会话，待复核。" if field and "home_static" in checks
              else "缺少现场来源标记或同周期清零记录，仅供本地检查，禁止作为实测发布。")
    mx_ok = model["mx_range_Nm"] >= .01 and (model["mx_prediction_correlation"] or 0) >= .8
    if not mx_ok:
        raise ValueError("Mx response check failed")
    model.update(field_marker=field, source=source, basis="10 static FC04 blocks", checks=checks,
                 equivalent_mass_kg=abs(model["parameters"]["signed_mass"]), mx_response_passed=mx_ok)
    result.update(source=source)
    geometry_bounds(result, geometry)
    dest = OUT if publish else d/"review"
    if dest.is_symlink() or any((dest/name).is_symlink() for name in (*ARTIFACTS, "REPORT.md", "figures", FIGURE)):
        raise ValueError("refusing linked output")
    if publish and any((dest/name).exists() for name in ARTIFACTS):
        raise FileExistsError("review existing B1.2 results before replacing")
    dest.mkdir(exist_ok=True)
    with TemporaryDirectory(dir=d) as tmp:
        temp = Path(tmp)
        for name, data in ((ARTIFACTS[0], model), (ARTIFACTS[2], result)):
            (temp/name).write_text(json.dumps(data, indent=2, ensure_ascii=False, allow_nan=False)+"\n",
                                   encoding="utf8")
        with (temp/ARTIFACTS[1]).open("w", encoding="utf8", newline="") as f:
            writer = csv.writer(f, lineterminator="\n")
            writer.writerow(["id", "split", "delta_j4_deg", "delta_j5_deg", "n", "seconds",
                             "qx", "qy", "qz", "qw", *AXES, *("residual_"+axis for axis in AXES)])
            for i, b in enumerate(blocks):
                writer.writerow([i+1, "train" if TRAIN[i] else "valid", *OFFSETS[i],
                                 len(b), b[-1, 0], *q[i], *y[i], *residual[i]])
        draw(temp/FIGURE, model, y, residual, result)
        previous = ""
        if publish:
            previous = (dest/"REPORT.md").read_text(encoding="utf8")
            if (dest/FIGURE).exists():
                archive = FIGURE.with_name("b1_ft_calibration_pre_b12.png")
                if (dest/archive).exists() or (dest/archive).is_symlink():
                    raise FileExistsError("historical figure already archived")
                shutil.copyfile(dest/FIGURE, dest/archive)
                previous = previous.replace(FIGURE.as_posix(), archive.as_posix())
        (temp/"REPORT.md").write_text(previous + ("\n" if previous else "") + report(model, result),
                                      encoding="utf8")
        (dest/FIGURE.parent).mkdir(exist_ok=True)
        for name in (*ARTIFACTS, FIGURE, "REPORT.md"):
            (temp/name).replace(dest/name)
    return dest


if __name__ == "__main__":
    parser = argparse.ArgumentParser(allow_abbrev=False)
    parser.add_argument("session", type=Path)
    parser.add_argument("--geometry", type=float, nargs=4, metavar=("Z_MM", "R_MM", "DZ_MM", "MU"))
    parser.add_argument("--publish", action="store_true", help="install field results after review")
    args = parser.parse_args()
    destination = export(args.session, args.geometry, publish=args.publish)
    print((destination/"REPORT.md").read_text(encoding="utf8").split("## B1.2 ")[-1])
