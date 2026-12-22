"""T23. Freeze a fit-only load model before opening any validation trajectory."""
import json
import os
from pathlib import Path
import numpy as np

from policy.load_model import BLOCKS, CHANNELS, VERSION, TIMES, features, predict, vector
from .decision_data import project
from .peg_pilot import STAGES, ACTIONS, classify
from .records import ROOT, record_run, _sha256, _write_json
from .split import write_rows, partition

CONFIG = ROOT/"configs"/"load_model.json"


def checked(path, expected):
    if _sha256(path) != expected:
        raise ValueError(f"archive digest mismatch: {path}")
    return path


class Archive:
    def __init__(self, cfg):
        self.base = ROOT/"outputs"/"peg_pilot"/cfg["source_run"]
        manifest = checked(self.base/"manifest.json", cfg["source_manifest_sha256"])
        meta = json.loads(manifest.read_bytes())
        if meta["stage"] != "peg_pilot" or meta["status"] != "completed":
            raise ValueError("incomplete source")
        self.hashes = meta["artifact_sha256"]
        self.cfg = self.read("config.json")
        self.split = self.read("split.json")
        plan = self.read("plan.json")
        groups, conflicts = partition(plan)
        if (conflicts or groups != self.split["assignments"]
                or len({g["group_id"] for g in groups}) != len(groups)):
            raise ValueError("invalid frozen split")
        self.groups = groups

    def read(self, name):
        return json.loads(checked(self.base/name, self.hashes[name]).read_bytes())

    def samples(self, role):
        if role not in ("model_fit", "validation"):
            raise ValueError("only fitting and validation permitted")
        for g in self.groups:
            if g["split_role"] != role:
                continue
            eid = g["episode_id"]
            row = self.read(eid+"/status.json")
            if (row["split_role"] != role or row["group_id"] != g["group_id"]
                    or row["status"] != "ok" or row["episode_id"] != eid):
                raise ValueError(f"invalid trajectory {eid}")
            log = self.read(eid+"/sensors.json")
            step = row["decision_step"]
            messages = {k: log["decision"][k]["frames"] for k in ("vision", "wrist", "pose")}
            view = project(messages, step, log["dt_s"], self.cfg["sensors"], selected=True)
            modes, _ = classify(view, self.cfg)
            if (view != self.read(eid+"/visible.json") or "|".join(modes) != row["modes"]
                    or step != 600 or log["dt_s"] != .0005):
                raise ValueError(f"observation mismatch {eid}")
            name = eid+"/trace.npy"
            trace = np.load(checked(self.base/name, self.hashes[name]))
            if trace.shape != (801, 14) or not np.array_equal(trace[:, 0], np.arange(801)):
                raise ValueError(f"bad trace {eid}")
            # Reconstruct the noisy prefilter wrist at the eight history samples
            # and all five horizons. Both use the peg upper end in task axes.
            wrist = self.cfg["sensors"]["wrist"]
            for i in [f["sampled"] for f in messages["wrist"]] + list(range(640, 801, 40)):
                raw = log["raw_wrist"][i//4]
                rng = np.random.default_rng([row["seed"], 1, i//4])
                expected = trace[i, -6:] + wrist["bias"] + rng.normal(0, wrist["noise_std"])
                if raw["sampled"] != i or not np.array_equal(expected, raw["value"]):
                    raise ValueError(f"wrist timing or channel mismatch {eid}/{i}")
            sample = dict(episode_id=eid, group_id=g["group_id"], role=role, modes=modes,
                          action=row["action"], delta=[row[f"d{axis}_m"] for axis in "xyz"],
                          view=view, targets=vector(trace[640::40, -6:], (5, 6)))
            if role == "model_fit":
                sample["error"] = vector([row[f"e{a}_m"] for a in "xyz"], (3,))
            yield sample


def standardize(x):
    mean = x.mean(axis=0)
    scale = x.std(axis=0)
    scale[scale == 0] = 1.
    return (x-mean)/scale, mean, scale


def fit_block(samples, block, cfg):
    x = np.array([np.r_[features(s["view"], s["delta"], block), s["error"]] for s in samples])
    norm, center, scale = standardize(x)
    design = np.column_stack([np.ones(len(x)), norm])
    singular = np.linalg.svd(design, compute_uv=False)
    rank = int(np.sum(singular > singular[0]*cfg["relative_rank_cutoff"]))
    cond = float(singular[0]/singular[-1]) if rank == design.shape[1] else None
    if rank < design.shape[1]:
        raise ValueError(f"insufficient rank {rank}/{design.shape[1]} for {block}")
    result = dict(input_mean=center.tolist(), input_scale=scale.tolist(),
                  singular_values=singular.tolist(), horizons={})
    gram = norm.T @ norm + cfg["ridge"]*np.eye(norm.shape[1])
    for k, ms in enumerate(TIMES):
        y = np.array([s["targets"][k, BLOCKS[block]] for s in samples])
        yn, ym, ys = standardize(y)
        # Standardized ridge, unpenalized intercept. Export SI coefficients.
        coef = np.linalg.solve(gram, norm.T @ yn).T * ys[:, None] / scale
        result["horizons"][str(ms)] = dict(
            b=(ym-coef @ center).tolist(), H=coef[:, :6].tolist(), B=coef[:, 6:9].tolist(),
            C=coef[:, 9:].tolist(), output_mean=ym.tolist(), output_scale=ys.tolist(),
            constant_channels=(y.std(axis=0)==0).tolist())
    return result, dict(n=len(x), columns=design.shape[1], effective_rank=rank, condition=cond)


def fit(samples, cfg):
    if (cfg["version"] != VERSION or not 0 < cfg["ridge"] < np.inf
            or not 0 < cfg["relative_rank_cutoff"] < 1 or not samples
            or any(s["role"] != "model_fit" for s in samples)
            or len({s["group_id"] for s in samples}) != len(samples)):
        raise ValueError("invalid fitting configuration or groups")
    model = dict(version=VERSION, source=cfg, modes={}, frame="peg_task",
                 reference_point="peg_upper_end", channels=CHANNELS, calibrated=False)
    ranks = []
    for mode in STAGES:
        subset = [s for s in samples if mode in s["modes"]]
        counts = {a:sum(s["action"] == a for s in subset) for a in ACTIONS}
        if not all(counts.values()):
            raise ValueError(f"missing action in {mode}")
        model["modes"][mode] = {}
        for block in BLOCKS:
            params, stats = fit_block(subset, block, cfg)
            model["modes"][mode][block] = params
            ranks.append(dict(mode=mode, block=block, **stats, **counts))
    return model, ranks


def rms(values):
    return float(np.sqrt(np.mean(np.square(values))))


def evaluate(model, samples):
    rows = []
    for s in samples:
        if s["role"] != "validation":
            raise ValueError("expected independent validation")
        baseline = np.mean([v["wrench"] for v in s["view"]["wrist"]["values"]], axis=0)
        for mode in s["modes"]:
            for k, ms in enumerate(TIMES):
                y = s["targets"][k]
                pred = predict(model, mode, ms, s["view"], s["delta"])
                err = y-pred
                row = dict(episode_id=s["episode_id"], group_id=s["group_id"], mode=mode,
                           action=s["action"], ms=ms)
                for j, key in enumerate(CHANNELS):
                    row[key] = y[j]
                    row["pred_"+key] = pred[j]
                    row["residual_"+key] = err[j]
                for block, sl in BLOCKS.items():
                    row[block] = np.linalg.norm(err[sl])
                    row["hold_"+block] = np.linalg.norm((y-baseline)[sl])
                rows.append(row)
    metrics, directions = [], []
    for mode in STAGES:
        subset = [r for r in rows if r["mode"] == mode]
        for block, sl in BLOCKS.items():
            for ms in TIMES:
                part = [r for r in subset if r["ms"] == ms]
                errors = [r[block] for r in part]
                b = model["modes"][mode][block]["horizons"][str(ms)]["B"]
                steps = np.linalg.norm(b, axis=0)*.0001
                metrics.append(dict(mode=mode, block=block, ms=ms, n=len(part),
                    rmse=rms(errors), maximum=max(errors),
                    hold_rmse=rms([r["hold_"+block] for r in part]),
                    **dict(zip(("step_x","step_y","step_z"), steps)),
                    **{f"rmse_{c}":rms([r["residual_"+c] for r in part]) for c in CHANNELS[sl]}))
            for action in ACTIONS:
                part = [r for r in subset if r["action"] == action]
                directions.append(dict(mode=mode, block=block, action=action,
                    families=len({r["group_id"] for r in part}),
                    rmse=rms([r[block] for r in part]) if part else None))
    return rows, metrics, directions


def plots(folder, rows):
    os.environ.setdefault("MPLCONFIGDIR", str(ROOT/".tmp"/"matplotlib"))
    from matplotlib.figure import Figure
    for block, sl in BLOCKS.items():
        fig = Figure(figsize=(10, 7), layout="constrained")
        axs = fig.subplots(3, 3, sharex=True, sharey="row")
        unit, factor = ("mN", 1e3) if block == "force" else ("µN m", 1e6)
        for col, mode in enumerate(STAGES):
            axs[0, col].set_title(mode.capitalize())
            for i, key in enumerate(CHANNELS[sl]):
                ax = axs[i, col]
                ax.axhline(0, color="0.65", lw=.8)
                for action in ACTIONS:
                    part = [r for r in rows if r["mode"] == mode and r["action"] == action]
                    if part:
                        ax.plot([r["ms"] for r in part],
                                [r["residual_"+key]*factor for r in part],
                                marker=".", lw=1.25, label=action)
                ax.set_xticks(TIMES)
                if not col:
                    ax.set_ylabel(f"{key[:2].upper()} ({unit})")
                if i == 2:
                    ax.set_xlabel("Horizon (ms)")
        fig.suptitle("Validation residuals   /   measured − predicted")
        fig.legend(*axs[0, 0].get_legend_handles_labels(), loc="outside lower center",
                   ncols=len(ACTIONS), frameon=False)
        fig.savefig(folder/(block+".png"), dpi=150)


def run(config=CONFIG):
    with record_run("identify", Path(config)) as rec:
        source = Archive(rec.parameters)
        train = list(source.samples("model_fit"))
        model, ranks = fit(train, rec.parameters)
        model["fit_groups"] = [s["group_id"] for s in train]
        file = rec.path/"model.json"
        _write_json(file, model)
        rec.event("frozen", _sha256(file))
        write_rows(rec.path/"rank_report.csv", list(ranks[0]), ranks)
        frozen = json.loads(file.read_bytes())
        validation = list(source.samples("validation"))
        if set(frozen["fit_groups"]) & {s["group_id"] for s in validation}:
            raise ValueError("fit/validation overlap")
        rows, metrics, directions = evaluate(frozen, validation)
        for name, table in [("residuals", rows), ("metrics", metrics), ("directions", directions)]:
            write_rows(rec.path/(name+".csv"), list(dict.fromkeys(k for r in table for k in r)), table)
        plots(rec.path/"figures", rows)
        rec.summary.update(version=VERSION, model_sha256=_sha256(file), fit_groups=len(train),
                           validation_groups=len(validation), calibrated=False,
                           validation_rows=len(rows), results={})
        for stat in ranks:
            mode, block = stat["mode"], stat["block"]
            part = [m for m in metrics if m["mode"] == mode and m["block"] == block]
            rec.summary["results"][mode+"/"+block] = dict(
                rmse=rms([m["rmse"] for m in part]), hold_rmse=rms([m["hold_rmse"] for m in part]),
                steps_above_rmse=sum(int(m["step_"+a] > m["rmse"]) for m in part for a in "xyz"))
    return rec.path


if __name__ == "__main__":
    print(run())
