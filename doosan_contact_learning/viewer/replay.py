"""Simulation time and recorded rows are independent of the display frame rate."""
import csv
from dataclasses import dataclass
import hashlib
import json
from pathlib import Path

import mujoco
import numpy as np

from contact_sim.plant import bore_model_xml, free_model_xml, tracking_samples
from experiments.approach import DEFAULT_CONFIG, validate_config
from experiments.coaxial import BORE_CONFIG, compare


@dataclass
class Replay:
    xml: str
    cfg: dict
    source: str
    times: np.ndarray
    positions: np.ndarray
    velocities: np.ndarray
    commands: np.ndarray
    references: np.ndarray
    ref_velocities: np.ndarray
    errors: np.ndarray

    free_z: np.ndarray | None
    free_vz: np.ndarray | None

    @property
    def bore(self):
        return self.free_z is not None

    @classmethod
    def load(cls, directory=None, *, bore=False):
        if directory is None:
            config = BORE_CONFIG if bore else DEFAULT_CONFIG
            cfg = json.loads(config.read_text())
            validate_config(cfg, bore=bore)
            xml = bore_model_xml(cfg) if bore else free_model_xml(cfg)
            model = mujoco.MjModel.from_xml_string(xml)
            rows = list(tracking_samples(model, cfg))
            if bore:
                free = mujoco.MjModel.from_xml_string(free_model_xml(cfg))
                rows = [compare(a, b) for a, b in zip(rows, tracking_samples(free, cfg), strict=True)]
            source = config.name
        else:
            directory = Path(directory)
            manifest = json.loads((directory / "manifest.json").read_text())
            if (not isinstance(manifest, dict) or manifest.get("stage") not in ("approach_free", "approach_bore")
                    or manifest.get("status") != "completed"):
                raise ValueError("请选择已完成的 T06 或 T08 运行目录")
            bore = manifest["stage"] == "approach_bore"
            samples = "tracking.csv" if bore else "samples.csv"
            for name in ("config.json", "model.xml", samples):
                digest = hashlib.sha256((directory / name).read_bytes()).hexdigest()
                if digest != manifest["artifact_sha256"][name]:
                    raise ValueError(f"文件校验失败  {name}")
            cfg = json.loads((directory / "config.json").read_text())
            validate_config(cfg, bore=bore)
            xml = (directory / "model.xml").read_text()
            if xml != (bore_model_xml(cfg) if bore else free_model_xml(cfg)):
                raise ValueError("模型与当前的仿真模型不一致")
            with (directory / samples).open(newline="") as stream:
                rows = list(csv.DictReader(stream))
            source = directory.name

        def column(key):
            v = np.array([float(row[key]) for row in rows])
            if not np.isfinite(v).all():
                raise ValueError(f"无效数值  {key}")
            return v

        def xyz(pattern):
            return np.column_stack([column(pattern.format(a)) for a in "xyz"])

        times = column("time_s")
        dt = cfg["physics_dt_s"]
        n = 1 + round((cfg["move_duration_s"] + cfg["hold_duration_s"]) / dt)
        if len(times) != n or not np.allclose(times, np.arange(n)*dt, rtol=0, atol=1e-12):
            raise ValueError("样本数量或物理时间与配置不一致")
        return cls(xml, cfg, source, times, xyz("{}_m"), xyz("v{}_m_s"),
                   xyz("cmd_{}_m"), xyz("ref_{}_m"), xyz("ref_v{}_m_s"), column("error_m"),
                   column("free_z_m") if bore else None, column("free_vz_m_s") if bore else None)

    def index_at(self, seconds):
        return int(np.clip(round(seconds / self.cfg["physics_dt_s"]), 0, len(self.times)-1))

    def apply(self, model, data, index):
        # The physics trajectory is computed once. Only this display copy is restored.
        data.time = self.times[index]
        data.qpos[:] = self.positions[index]
        data.qvel[:] = self.velocities[index]
        data.ctrl[:] = self.commands[index]
        mujoco.mj_forward(model, data)
