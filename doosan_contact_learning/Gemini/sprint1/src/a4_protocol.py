"""Frozen S1-A4 protocol. Only SensorInput crosses into the online solver."""
from dataclasses import dataclass
from functools import lru_cache
from pathlib import Path

import numpy as np
from assembly_lab.v7_joint import disturbance
from .a2_geometry import FIXTURES, Fixture
from .a3_theorem import D12_FIXTURE
from .run_a2 import LOCAL as A2_LOCAL

OUT = Path(__file__).resolve().parents[1]/"results/A4"
LOCAL = A2_LOCAL.parent/"A4"
D13 = D12_FIXTURE
METHODS = ("M1_vision_only", "M2_wrench_heuristic", "M3_fixed_weight_fusion",
           "M4_adaptive_conf_fusion", "F1_rigid_convex", "F2_compliant_convex")
PURE = "pure_wrench_no_yaw"
SENS = "F2_cap_1mm"
CAP = .5
CAL, XJC = "calibrated_window_budget", "xjc_conservative_budget"
LIGHT, PRELOAD, OLD = "light", "preload", "no_frame"
SEED = 270214
INDICES = (4, 5, 8, 9)
ENDPOINTS = ("physically_seated", "no_side_load_seated", "fixture_strict_ok")


@dataclass(frozen=True)
class Budget:
    name: str
    force: float
    torque: float


CONSERVATIVE = Budget(XJC, .15, .010)


@lru_cache(maxsize=1)
def calibrate():
    """4096 separate D13 noise streams, one five-sample mean per stream."""
    rng = np.random.default_rng(SEED)
    ticks = rng.integers(600, 2701, size=4096)
    means = np.array([disturbance(20001+2*i)[t-80:t+1:20].mean(axis=0)
                      for i, t in enumerate(ticks)])
    eps = np.quantile(np.linalg.norm(means.reshape(-1, 2, 3), axis=2), .995, axis=0)
    return Budget(CAL, *map(float, eps))


@dataclass(frozen=True)
class SensorInput:
    fixture: Fixture
    post_height: float | None
    camera: tuple
    radius: float
    yaw_error: float
    z: float
    wrench: tuple
    budget: Budget


def jobs():
    for i in range(32, 48):
        for h in (20, 30, 40):
            yield -1, i, h
    for j in INDICES:
        for i in range(32):
            yield j, i, 0


def name(job):
    j, i, h = job
    return f"D13-{i}-H{h}" if j < 0 else f"{FIXTURES[j].key}-{i:02d}"
