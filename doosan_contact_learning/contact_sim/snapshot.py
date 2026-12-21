"""Checkpoints at physics-step boundaries for the three-slide tracking plant."""
from dataclasses import asdict, dataclass
import hashlib
import json

import mujoco as mj
import numpy as np

from .admittance import AdmittanceConfig, AdmittanceState, LateralAdmittance

SPEC = mj.mjtState.mjSTATE_INTEGRATION


class TrackingRun:
    """The next integration step also indexes the optional world-force sequence."""

    def __init__(self, model, cfg, admittance=None, *, forces_n=None):
        self.model = model
        self.cfg = cfg
        self.data = mj.MjData(model)
        self.data.qpos[:] = cfg["initial_center_world_m"]
        self.admittance = admittance
        if admittance is not None:
            admittance.reset()
        self.force_sum = np.zeros(3)
        self.mean_task = np.zeros(3)
        self.step = 0
        self.finished = False
        self.rng = np.random.Generator(np.random.PCG64(cfg.get("seed", 0)))
        self.forces_n = None
        if forces_n is not None:
            forces = np.array(forces_n, dtype=float, copy=True)
            if forces.ndim != 2 or forces.shape[1] != 3 or not np.isfinite(forces).all():
                raise ValueError("Expected finite world forces with shape (N, 3)")
            self.forces_n = forces
        # JSON records for consumer-owned observation queues and score bookkeeping.
        self.records = {"history": [], "pending": [], "score": {}}

    def samples(self, **kwargs):
        from .plant import _tracking_samples
        return _tracking_samples(self, **kwargs)


@dataclass(frozen=True)
class Snapshot:
    """Immutable bytes isolate both the source and every subsequent branch."""
    metadata: str
    model: bytes
    integration: bytes
    forces: bytes

    @classmethod
    def capture(cls, run, parent=""):
        binary = np.empty(mj.mj_sizeModel(run.model), dtype=np.uint8)
        mj.mj_saveModel(run.model, buffer=binary)
        state = np.empty(mj.mj_stateSize(run.model, SPEC))
        mj.mj_getState(run.model, run.data, state, SPEC)
        ctrl = run.admittance
        info = dict(schema=1, mujoco=mj.__version__, parent=parent,
                    model_sha256=hashlib.sha256(binary).hexdigest(),
                    cfg=run.cfg, step=run.step, finished=run.finished,
                    force_sum=run.force_sum.tolist(), mean_task=run.mean_task.tolist(),
                    controller=asdict(ctrl.config) if ctrl else None,
                    memory=asdict(ctrl.state) if ctrl else None,
                    rng=run.rng.bit_generator.state, records=run.records,
                    has_forces=run.forces_n is not None)
        return cls(json.dumps(info, allow_nan=False), binary.tobytes(), state.tobytes(),
                   run.forces_n.tobytes() if run.forces_n is not None else b"")

    def save(self, path):
        with open(path, "wb") as stream:
            np.savez_compressed(stream, metadata=self.metadata,
                                model=np.frombuffer(self.model, np.uint8),
                                integration=np.frombuffer(self.integration, np.float64),
                                forces=np.frombuffer(self.forces, np.float64))

    @classmethod
    def load(cls, path):
        with np.load(path, allow_pickle=False) as archive:
            return cls(archive["metadata"].item(), archive["model"].tobytes(),
                       archive["integration"].tobytes(), archive["forces"].tobytes())

    def restore(self):
        info = json.loads(self.metadata)
        if info["schema"] != 1 or info["mujoco"] != mj.__version__:
            raise ValueError("Incompatible snapshot or MuJoCo version")
        if hashlib.sha256(self.model).hexdigest() != info["model_sha256"]:
            raise ValueError("Model checksum mismatch")
        model = mj.MjModel.from_binary_path("plant.mjb", {"plant.mjb": self.model})
        ctrl = None
        if info["controller"] is not None:
            ctrl = LateralAdmittance(AdmittanceConfig(**info["controller"]))
        forces = np.frombuffer(self.forces).reshape(-1, 3) if info["has_forces"] else None
        run = TrackingRun(model, info["cfg"], ctrl, forces_n=forces)
        if ctrl:
            ctrl.restore(AdmittanceState(**{k: tuple(v) for k, v in info["memory"].items()}))
        run.step = info["step"]
        run.finished = info["finished"]
        run.force_sum[:] = info["force_sum"]
        run.mean_task[:] = info["mean_task"]
        run.records = info["records"]
        run.rng.bit_generator.state = info["rng"]
        state = np.frombuffer(self.integration).copy()
        if state.size != mj.mj_stateSize(model, SPEC) or not np.isfinite(state).all():
            raise ValueError("Invalid integration state")
        mj.mj_setState(model, run.data, state, SPEC)
        if abs(run.data.time - run.step * model.opt.timestep) > 1e-12:
            raise ValueError("Inconsistent snapshot clock")
        # The next mj_step (or terminal mj_forward) refreshes derived fields once.
        return run
