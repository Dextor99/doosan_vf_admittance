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


def load_session(d):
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
        return "无有效界" if x is None else f"{x:.6g}"

    text = [
        "## B1.2 夹具重力标定与悬空噪声",
        "",
        model["source"],
        "",
        "法兰姿态按 M0609 标称运动学及关节抽样计算，安装旋转假设为单位四元数。"
        "关节抽查不能证明连续静止或伺服状态。独立挂重增益验证仍待补。",
        "",
        f"Mx 极差 {fmt(model['mx_range_Nm'])} N·m，姿态均值与模型预测的相关系数 "
        f"{fmt(model['mx_prediction_correlation'])}。7 个训练姿态拟合 10 个参数，另留出 3 个姿态。",
        "",
        "|通道|训练 RMSE|训练最大绝对误差|留出 RMSE|留出最大绝对误差|",
        "|---|---:|---:|---:|---:|",
    ]
    for i, axis in enumerate(AXES):
        values = [fmt(model[group][key][i]) for group in ("train", "held_out")
                  for key in ("rmse", "max_abs")]
        text.append("|" + "|".join([axis + (" (N)" if i < 3 else " (N·m)"), *values]) + "|")
    g = result["geometry"]
    status = "G4 假设示例，现场几何未提供" if "G4" in result["geometry_status"] else "现场提供的几何与摩擦参数"
    text += [
        "",
        f"悬空记录 {result['n']} 帧，时长 {fmt(result['seconds'])} s，均频 {fmt(result['Hz'])} Hz，"
        f"间隔标准差 {fmt(result['jitter_sd_ms'])} ms。各窗口先求重力补偿残差的向量均值，"
        "再对范数取 99.5% 分位数，保留均值偏差。",
        "",
        f"定理 1b 采用{status}。z = {g['z_mm']:g} mm，R = {g['radius_mm']:g} mm，"
        f"δz = {g['dz_mm']:g} mm，μ = {g['mu']:g}。预载不超过力界时不报告有限反演半径。",
        "",
        "|帧数|εf (N)|ετ (N·m)|0.5 N 下 ρ (mm)|2 N 下 ρ (mm)|3.5 N 下 ρ (mm)|5 N 下 ρ (mm)|",
        "|---:|---:|---:|---:|---:|---:|---:|",
    ]
    for k, row in result["windows"].items():
        values = [row["eps_f_N"], row["eps_tau_Nm"], *(row["rho_mm"][str(v)] for v in LOADS)]
        text.append("|" + "|".join([k, *map(fmt, values)]) + "|")
    text.extend(["", f"![Mx 与残差对照]({FIGURE.as_posix()})", ""])
    return "\n".join(text)


def draw(path, model, y, residual):
    from matplotlib.figure import Figure
    fig = Figure(figsize=(12, 4.1), layout="constrained")
    ax, bx, cx = fig.subplots(1, 3, gridspec_kw={"width_ratios": [1.5, 1, 1]})
    fig.suptitle("B1.2   /   Gravity compensation" + ("" if model["field_marker"] else "   ·   Unverified input"))
    ids = np.arange(1, 11)
    ax.plot(ids, y[:, 3]-residual[:, 3], color="#59687d", label="Model")
    ax.set(title="Mx by pose", xlabel="Pose", ylabel="N m", xticks=ids)
    for mask, group, label, color, dx in ((TRAIN, "train", "Train", "#007971", -.17),
                                           (~TRAIN, "held_out", "Holdout", "#c25325", .17)):
        ax.scatter(ids[mask], y[mask, 3], label=label, color=color, zorder=3)
        for axis, index, title, unit in ((bx, 0, "Force RMSE", "N"), (cx, 3, "Moment RMSE", "N m")):
            axis.bar(np.arange(3)+dx, model[group]["rmse"][index:index+3], .32, color=color)
            axis.set(title=title, ylabel=unit, xticks=np.arange(3), xticklabels=AXES[index:index+3])
    for axis in (ax, bx, cx):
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
    blocks, block, checks = load_session(d)
    model, q, y, residual, result, _ = evaluate(blocks, block)
    source = "现场会话，待复核。" if field else "缺少现场来源标记，仅供本地检查，禁止作为实测发布。"
    model.update(field_marker=field, source=source, basis="10 static FC04 blocks", checks=checks)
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
        draw(temp/FIGURE, model, y, residual)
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
