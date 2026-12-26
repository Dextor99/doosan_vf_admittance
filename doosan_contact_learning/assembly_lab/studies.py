"""Portable offline experiments. Each invocation owns a new directory."""
import csv
from datetime import datetime
from hashlib import sha256
import json
from pathlib import Path
import sys
from tempfile import mkdtemp
import mujoco as mj
import numpy as np

from .design import Design, ROOT
from .protocols import STORE, settings

FORCE = ("Fx_N", "Fy_N", "Fz_N", "Mx_Nm", "My_Nm", "Mz_Nm")


def dump(path, data):
    path.write_text(json.dumps(data, ensure_ascii=False, indent=2, allow_nan=False,
                               default=lambda x: x.tolist())+"\n", encoding="utf8")


def read(path):
    return json.loads(path.read_text(encoding="utf8"))


def table(path, rows):
    with path.open("w", encoding="utf-8-sig", newline="") as stream:
        writer = csv.DictWriter(stream, list(dict.fromkeys(k for row in rows for k in row)))
        writer.writeheader()
        writer.writerows(rows)


def prepare(key, design, selected, params=None, varied=None, store=STORE):
    params = settings(key, params)
    if key == "height":
        from .v7_height import scene
        design = scene(int(params["parent"]),int(params["height"]),params["feed"])
        selected = varied = 3
    if key == "joint":
        from .v7_joint import scene
        design = scene(int(params["parent"]))
        selected = varied = 3
    if key == "sixd":
        from .v7_contact import scene
        design = scene(params)
        selected = varied = 3
    varied = selected if varied is None else varied
    if not all(-1 <= i < len(design.parts) for i in (selected, varied)):
        raise ValueError("无效的工件编号")
    store.mkdir(parents=True, exist_ok=True)
    folder = Path(mkdtemp(dir=store, prefix=datetime.now().strftime("%Y%m%d_%H%M%S_")+key+"_"))
    design.save(folder/"scene.json")
    dump(folder/"study.json", dict(key=key, selected=selected, varied=varied, params=params))
    return folder


def wrench_channels(wrench, observed=None):
    names = dict(norm_N=np.linalg.norm(wrench[:, :3], axis=1),
                 norm_Nm=np.linalg.norm(wrench[:, 3:], axis=1))
    names.update(zip(FORCE, wrench.T))
    if observed is not None:
        names.update(zip(("obs_"+k for k in FORCE), observed.T))
        names["obs_norm_N"] = np.linalg.norm(observed[:, :3], axis=1)
        names["obs_norm_Nm"] = np.linalg.norm(observed[:, 3:], axis=1)
    return names


def file_hash(path):
    return sha256(path.read_bytes()).hexdigest()


class Run:
    def __init__(self, folder):
        self.path = folder
        self.spec = read(folder/"study.json")
        self.key = self.spec["key"]
        self.config = settings(self.key, self.spec["params"])
        self.design = Design.load(folder/"scene.json")
        self.selected, self.varied = self.spec["selected"], self.spec["varied"]
        self.rows, self.extra, self.inputs = [], {}, {}
        self.index = 0

    def track(self, *paths):
        for path in paths:
            self.inputs[str(path.relative_to(ROOT))] = file_hash(path)

    def start(self, name, total):
        self.index += 1
        print(f"{self.index} / {total}    {name}", flush=True)

    def record(self, title, metrics, time, channels, *, qpos=None, model=None, events=(), raw=None):
        tag = f"trial_{len(self.rows)+1:03d}"
        t = np.asarray(time)
        channels = dict(time_s=t, **channels)
        if (not len(t) or not np.isfinite(t).all() or np.any(np.diff(t) <= 0)
                or any(v.shape != t.shape or np.isinf(v).any() for v in channels.values())):
            raise ValueError("轨迹时间或通道长度异常")
        f = channels["norm_N"]
        first = np.flatnonzero(f > 1e-6)
        peak = int(f.argmax())
        data = dict(metrics)
        data.update(first_ms=float(t[first[0]]*1000) if len(first) else None,
                    peak_ms=float(t[peak]*1000), samples=len(t))
        if "norm_Nm" in channels:
            data.setdefault("peak_nm", float(max(channels["norm_Nm"])))
        matrix = np.column_stack(list(channels.values()))
        np.savetxt(self.path/(tag+".csv"), matrix, fmt="%.12g", delimiter=",",
                   header=",".join(channels), comments="")
        arrays = dict(channels)
        if qpos is not None:
            arrays.update(qpos=qpos)
        if raw is not None:
            arrays.update(raw=raw)
        np.savez_compressed(self.path/(tag+".npz"), **arrays)
        self.rows.append(dict(title=title, tag=tag, metrics=data, model=model, events=list(events),
                              channels=list(channels)[1:]))

    def finish(self):
        if not self.rows:
            raise ValueError("所选条件没有可用实验")
        for package in ("assembly_lab", "experiments", "contact_sim", "policy"):
            self.track(*sorted((ROOT/package).glob("*.py")))
        table(self.path/"summary.csv", [dict(trial=r["title"], **r["metrics"]) for r in self.rows])
        files = {p.name: file_hash(p) for p in sorted(self.path.iterdir()) if p.is_file()}
        record = dict(version=1, study=self.spec, rows=self.rows, extra=self.extra,
                      files=files, inputs=self.inputs, scope="offline development", numpy=np.__version__,
                      mujoco=mj.__version__, python=sys.version)
        tmp = self.path/"report.tmp"
        dump(tmp, record)
        tmp.replace(self.path/"report.json")


def execute(folder):
    run = Run(Path(folder))
    if (run.path/"report.json").exists():
        raise FileExistsError("已完成的实验不能覆盖")
    if run.key == "height":
        from .v7_height import run_study
        run_study(run)
    elif run.key == "joint":
        from .v7_joint import run_study
        run_study(run)
    elif run.key == "sixd":
        from .v7_contact import run_study
        run_study(run)
    elif run.key == "scene":
        from .sweep import sweep
        sweep(run)
    elif run.key == "geometry":
        from .clearance import outline, solve
        part = run.design.parts[run.selected] if run.selected >= 0 else None
        run.start("公共动作", 1)
        if run.config["profile"] == "V2 · 六边形":
            run.track(ROOT/"configs/d_outer_62x86_v1.json")
        run.extra = solve(outline(run.config, part), run.config)
        for item in run.extra["angles"]:
            metrics = {k: v for k, v in item.items() if k != "active"}
            metrics["reason"] = ("可行" if item["margin_mm"] > 1e-7 else
                                 "干涉" if item["upper_mm"] < -1e-7 else "临界")
            metrics["active_count"] = len(item["active"])
            run.rows.append(dict(title=f'{item["angle_deg"]:g}°', metrics=metrics))
    else:
        from .research import PROTOCOLS
        PROTOCOLS[run.key](run)
    run.finish()
    return run


def load_report(folder):
    report = read(folder/"report.json")
    if report["version"] != 1 or not report["rows"]:
        raise ValueError("无法识别实验记录")
    files = report["files"]
    for name, expected in files.items():
        if Path(name).name != name or file_hash(folder/name) != expected:
            raise ValueError("实验文件缺失或已修改  "+name)
    for i, r in enumerate(report["rows"], 1):
        if "tag" in r and r["tag"] != f"trial_{i:03d}":
            raise ValueError("实验序号异常")
    return report


if __name__ == "__main__":
    execute(sys.argv[1])
