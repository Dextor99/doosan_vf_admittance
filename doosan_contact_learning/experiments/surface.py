"""T32c engineering checks. No independent heterogeneity diagnostic is sampled."""
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict
import json

import numpy as np

from contact_sim.surface import SurfaceRun
from tasks.endpoints import SurfacePoint
from policy.surface import MENU
from .identify import checked
from .peg_dual import save
from .records import ROOT, record_run, _write_json, _sha256

CONFIG = ROOT/"configs"/"surface.json"
ROLES = ("model_fit", "residual_cal", "validation")


def plan(cfg):
    if (any(cfg[k] is not False for k in ("training","diagnostic","action_release"))
            or cfg["dt_s"] != .00025 or cfg["families_per_role"] != 12):
        raise ValueError("requires frozen surface development design")
    for i in range(36):
        seed = cfg["seed"]+i
        rng = np.random.default_rng(seed)
        shape = ("flat","slope","arc")[i%3]
        yield dict(group_id=f"surface_dev_{seed}", seed=seed, split_role=ROLES[i//12], shape=shape,
                   radius_m=rng.uniform(.125,.2) if shape=="arc" else 0.,
                   slope_rad=(-1)**i*rng.uniform(.03,.06) if shape=="slope" else 0.,
                   friction=rng.uniform(.012,.03), offset_m=rng.uniform(-65e-6,65e-6),
                   bias_rad=rng.uniform(-.008,.008))


def save_state(folder, snapshot):
    state, saved = snapshot
    np.save(folder/"integration.npy", state)
    _write_json(folder/"snapshot.json", dict(saved, normal=saved["normal"].tolist(),
                previous_cmd=saved["previous_cmd"].tolist(), points=[asdict(p) for p in saved["points"]]))


def restore(folder):
    data = json.loads((folder/"snapshot.json").read_bytes())
    data["points"] = [SurfacePoint(**p) for p in data["points"]]
    for k in ("normal","previous_cmd"):
        data[k] = np.array(data[k])
    return SurfaceRun.restore((np.load(folder/"integration.npy"), data))


def branch(run, action):
    start = run.step
    run.advance(400, MENU[action])
    return np.asarray(run.trace)[start:]


def collect(job):
    cfg, f, root, audit = job
    folder = root/f["group_id"]
    folder.mkdir()
    run = SurfaceRun(cfg, f)
    run.advance(80, MENU["nominal"])
    if run.failure or run.view() is None:
        raise ValueError("invalid surface prefix")
    save_state(folder, run.snapshot())
    _write_json(folder/"view.json", run.view())
    original = branch(run, "nominal")
    if len(original)!=400:
        raise ValueError("incomplete nominal")
    traces = {}
    for action in MENU:
        restored = restore(folder)
        if restored.view() != json.loads((folder/"view.json").read_bytes()):
            raise ValueError("view changed")
        trace = branch(restored, action)
        np.save(folder/(action+".npy"), trace)
        traces[action] = trace
    np.testing.assert_array_equal(original, traces["nominal"])
    if audit:
        for action in [*reversed(MENU), "nominal"]:
            np.testing.assert_array_equal(traces[action], branch(restore(folder), action))
    return dict(**f, reverse_replay=audit, continuous_match=True,
                short=sum(len(t)<400 for t in traces.values()))


def run():
    with record_run("surface", CONFIG) as rec:
        cfg = rec.parameters
        checked(ROOT/"configs"/"endpoints.json", cfg["endpoints_sha256"])
        families = list(plan(cfg))
        _write_json(rec.path/"plan.json", dict(menu=MENU, families=families))
        rec.event("frozen", _sha256(rec.path/"plan.json"))
        with ProcessPoolExecutor(max_workers=6) as pool:
            records = list(pool.map(collect, [(cfg,f,rec.path,i>=24) for i,f in enumerate(families)]))
        save(rec.path/"families.csv", records)
        rec.summary.update(groups=len(records), branches=len(records)*len(MENU),
                           short=sum(r["short"] for r in records), training=False, action_release=False)
    return rec.path


if __name__ == "__main__":
    print(run())
