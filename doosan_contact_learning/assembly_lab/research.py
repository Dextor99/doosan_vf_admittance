"""Adapters around the project's own development simulators and scoring code."""
from contextlib import contextmanager, redirect_stdout
import csv
from hashlib import sha256
from io import StringIO
import numpy as np
from .design import ROOT
from .studies import read, dump, wrench_channels
from .protocols import interval


@contextmanager
def destination(module, path, field="OUT"):
    """Legacy writers use a module constant. Only run in an isolated worker."""
    previous = getattr(module, field)
    try:
        setattr(module, field, path)
        yield
    finally:
        setattr(module, field, previous)


def csv_rows(path):
    with path.open(encoding="utf-8-sig", newline="") as f:
        return list(csv.DictReader(f))


def predict(run):
    from experiments import v70_d04_review as review
    if run.config["dataset"] == "P0":
        from experiments import v70_active as active
        run.start("V2 主动激励与拟合", 1)
        track_fixture(run)
        with destination(active, run.path), redirect_stdout(StringIO()):
            active.main()
        run.extra = read(run.path/"active.json")
        name = "prediction.csv"
    else:
        run.start("历史轨迹预测复核", 1)
        with destination(review, run.path), redirect_stdout(StringIO()):
            review.main()
        run.extra = read(run.path/"summary.json")
        name = "metrics.csv"
    for r in csv_rows(run.path/name):
        metrics = dict(phase=r["phase"], channel=r["channel"], count=int(r["count"]),
                       rmse=float(r["rmse"]), bias=float(r["bias"]), abs_p99=float(r["abs_p99"]))
        run.rows.append(dict(title=r["method"], metrics=metrics))


def yaw_trial(run, title, data, trace, model, events, extra):
    xyz, w = trace[:, :3]*1000, trace[:, 8:14]
    ch = wrench_channels(w)
    ch.update(zip(("x_mm", "y_mm", "z_mm"), xyz.T))
    ch.update(zip(("cmd_x_mm", "cmd_y_mm", "cmd_z_mm"), trace[:, 4:7].T))
    ch.update(yaw_deg=np.degrees(trace[:, 3]), cmd_yaw_deg=np.degrees(trace[:, 7]),
              penetration_mm=trace[:, 14]*1000, released=trace[:, 15], **extra)
    ch.update(zip(("drive_x_N", "drive_y_N", "drive_z_N"), trace[:, 16:19].T))
    release = np.flatnonzero(trace[:, 15])
    if len(release):
        events.append([int(release[0]), "释放"])
    run.record(title, data, np.arange(len(trace))*.001, ch, qpos=trace[:, :4],
               model=model, events=sorted(events), raw=trace)


def recovery(run):
    from experiments import v70_d05_recovery as demo
    from experiments.v70_d04_review import files
    cfg_path = ROOT/"configs/peg_factorial.json"
    run.track(cfg_path, *(p for block, p in files() if block < 4))
    cfg = read(cfg_path)
    frozen = demo.fit_frozen()
    run.extra["model_sha256"] = sha256(frozen.tobytes()).hexdigest()
    config = run.config
    key = config["scenario"]
    cases = demo.CASES
    if key == "自定区间":
        cases = {"custom": (interval(config["vision"]), interval(config["wrench"]))}
    elif key != "标准五组":
        cases = {key: cases[key]}
    model = dict(kind="native", spec=dict(cfg["I"], yaw_joint=True),
                 case=dict(task="I", error_x=0., error_y=0., yaw=0., mu=.18, chamfer_mm=0.))
    for name, outages in cases.items():
        run.start(name, len(cases))
        with destination(demo, run.path):
            result = demo.run_case(name, *outages, frozen, cfg)
        with np.load(run.path/(name+"_trace.npz"), allow_pickle=False) as archive:
            tr = archive["trace"]
        decisions = csv_rows(run.path/(name+"_decisions.csv"))
        events = []
        for sensor, outage in zip(("视觉", "力觉"), outages):
            if outage:
                events.extend([[outage[0], sensor+"中断"], [outage[1], sensor+"恢复"]])
        fields = ("vision_sample_ms", "tracking_sample_ms", "wrench_sample_ms", "observed_z_mm", "axial_target")
        channels = {k: np.full(len(tr), np.nan) for k in fields}
        channels["hold"] = np.zeros(len(tr))
        previous = None
        for r in decisions:
            t = int(r["time_ms"])
            if previous != r["state"]:
                events.append([t, r["state"]+" "+r["reason"]])
                previous = r["state"]
            channels["hold"][t:t+10] = int(previous == "hold")
            for k in fields:
                if r[k]:
                    channels[k][t:t+10] = float(r[k])
        channels["target_N"] = channels.pop("axial_target")*demo.SCALE[2]
        if result["end_ms"]:
            events.append([result["end_ms"], "开始落座保持"])
        yaw_trial(run, name, result, tr, model, events, channels)


def fasttrack(run):
    from experiments import fasttrack as ft
    from experiments.v60_b04_audit import BASE
    config = run.config
    rows = ft.expand(ft.groups()[config["parent"]])
    rows = [r for r in rows if r["budget_ms"] == config["budget"]
            and config["policy"] in ("全部", r["policy"])
            and config["latency"] in ("全部", r["revisit_latency_ms"])]
    run.track(ft.CONFIG, ft.old.CFG, BASE/"episodes.csv")
    cfg = read(ft.old.CFG)
    rules, ages = ft.history_rules(), read(ft.CONFIG)["max_age_ms"]
    world = ft.RecoveryWorld(cfg, ft.make_case(rows[0]), int(rows[0]["shift_mm"]))
    obs = ft.prefix(world)
    model = dict(kind="native", spec=world.spec, case=world.c)
    run.extra["prefix_sha256"] = sha256(world.prefix[0].tobytes()).hexdigest()
    for row in rows:
        method = row["policy"]
        name = method+" · "+row["revisit_latency_ms"]+" ms"
        run.start(name, len(rows))
        fn = ft.intervention(method) if method in ft.EXTRA else ft.choose
        r, log, raw = ft.execute(world, row, rules, ages, decision_fn=fn)
        ft.require(ft.passed(raw, r, world.ctl) == (r["reason"] == "ok"), "验收不一致")
        ft.require(np.array_equal(raw[:1400, :19], world.prefix[0]), "分支前缀不一致")
        r.update(margin_mm=ft.margin(obs), layer=ft.stratum(obs))
        events = [[e["use"], e["stage"]+" · "+e["kind"]] for e in log]
        dump(run.path/f"decisions_{run.index:03d}.json", log)
        yaw_trial(run, name, r, raw, model, events, {})


def paired(run):
    from experiments import mm_paired, mm_surface
    from contact_sim.paired_v54 import World
    surface = run.key == "surface"
    mod = mm_surface if surface else mm_paired
    run.track(mod.CFG)
    cfg, c = read(mod.CFG), run.config
    candidates = [p for p in mod.design(cfg) if p["profile"] == c["profile"]
                  and p["camera_mm"] == int(c["camera"])]
    if surface:
        case = next(p for p in candidates if p["axis"] == c["disturbance"] and p["block"] == int(c["block"]))
        if not 0 < c["target"] <= cfg["controller"]["max_n"] or not 0 <= c["wave"] <= 20:
            raise ValueError("目标力需为正且不超过保护阈值，波幅 0–20 mm")
        cfg["S"].update(target_n=c["target"], wave_mm=c["wave"])
        run.extra["surface"] = cfg["S"]
    else:
        case = next(p for p in candidates if p["task"] == c["task"] and p["azimuth"] == int(c["block"])
                    and (c["task"] == "P" or bool(p["yaw"]) == (c["yaw"] == "偏转")))
        world = World(cfg, case)
        prefix = world.tr[:world.k].copy()
        run.extra["prefix_sha256"] = sha256(prefix.tobytes()).hexdigest()
    run.extra["case"] = case
    methods = mod.METHODS if c["method"] == "全部" else [c["method"]]
    for method in methods:
        run.start(method, len(methods))
        if surface:
            tr, data = mod.follow(cfg, case, method)
            measured = np.where(tr[:, 0]*1000 < cfg["profiles"][case["profile"]]["delay_ms"], np.nan, tr[:, 4])
            channels = dict(norm_N=tr[:, 3], obs_norm_N=measured, arc_mm=tr[:, 1], z_mm=tr[:, 2]*1000,
                            cmd_z_mm=tr[:, 5]*1000, speed_mm_s=tr[:, 6]*1000, height_mm=tr[:, 7]*1000,
                            trim_mm=tr[:, 9]*1000, target_N=np.full(len(tr), c["target"]), backward=tr[:, 11])
            run.record(method, data, tr[:, 0], channels, events=[[1200, "开始扫描"]], raw=tr)
        else:
            tr, data = world.run(method)
            if not np.array_equal(tr[:world.k], prefix):
                raise ValueError("配对策略前缀不一致")
            measured = tr[:, 12:18].copy()
            measured[tr[:, 19] < 0] = np.nan
            ch = wrench_channels(tr[:, 6:12], measured)
            ch.update(zip(("x_mm", "y_mm", "z_mm", "cmd_x_mm", "cmd_y_mm", "cmd_z_mm"), tr[:, :6].T))
            ch.update(phase=tr[:, 18], sample_ms=tr[:, 19]*cfg["dt_ms"],
                      arrival_ms=tr[:, 20]*cfg["dt_ms"], penetration_mm=tr[:, 21])
            events = [[int(i)*cfg["dt_ms"], "阶段 "+str(int(tr[i, 18]))] for i in np.flatnonzero(np.diff(tr[:, 18]))+1]
            run.record(method, data, np.arange(len(tr))*world.dt, ch, qpos=tr[:, :3]*.001,
                       model=dict(kind="native", spec=world.spec, case=case), events=events, raw=tr)


PROTOCOLS = dict(predict=predict, recovery=recovery, fasttrack=fasttrack, paired=paired, surface=paired)


def track_fixture(run):
    run.track(ROOT/"configs/d_outer_62x86_v1.json", ROOT/"configs/d_fixture_concept_v2.json")


def p0_readings(raw, seed, stress):
    """Reconstruct only the arrived V2 samples from the fixed exogenous stream."""
    obs = np.full((len(raw), 6), np.nan)
    sample = np.full(len(raw), np.nan)
    rng, noise = np.random.default_rng(seed), np.zeros(6)
    for arrival in range(10, len(raw), 10):
        i = arrival-2
        reading = raw[i, 8:14].copy()
        if stress:
            noise = .9*noise+.43589*rng.normal(size=6)
            reading += (noise+(arrival-1)/3000)*np.array([.05]*3+[.001]*3)
        obs[arrival:arrival+10] = reading
        sample[arrival:arrival+10] = arrival-1
    return obs, sample


def p0(run):
    from itertools import product
    from shutil import copyfile
    from experiments import v70_pairs as pairs, v70_edge as edge, v70_sensitivity as sensitivity
    from experiments.v70_verify import accepted
    from policy.v70_menu import margin
    c = run.config
    mode = c["experiment"]
    track_fixture(run)
    fitted = pairs.OUT/"active.npz"
    run.track(fitted)
    copyfile(fitted, run.path/"active.npz")
    print("V2    公共探测与独立分支…", flush=True)
    if mode == "敏感性":
        idx, bias = map(int, c["sensitive"].split("/"))
        source = edge.EDGE/f"p{idx}.npz"
        run.track(source)
        with np.load(source, allow_pickle=False) as f:
            origin = f["origin"]
        if not 2 <= c["tau"] <= 100 or not 0 <= c["mu"] <= 10 or c["rep"] < 0:
            raise ValueError("接触时间常数 2–100 ms，摩擦 0–10，种子编号非负")
        rows, storage = sensitivity.run(((idx, bias), c["tau"], c["mu"], c["rep"]))
        traces = [storage[r["key"]] for r in rows]
    else:
        if mode == "配对":
            idx = int(c["parent"])
            stress, distance, sign = list(product((False, True), (0, 1, 3, 5), (-1, 1)))[idx % 16]
            with destination(pairs, run.path):
                rows = pairs.trial((idx, distance, sign, stress, sign if idx < 16 else -sign))
        else:
            idx = int(c["edge_id"])
            job = list(product((-5, -1, 1, 5), (-1, 1), (False, True)))[idx]
            with destination(edge, run.path, "EDGE"):
                rows = [r for r in edge.trial((idx, job)) if r["bias"] == int(c["bias_id"])]
        with np.load(run.path/f"p{idx}.npz", allow_pickle=False) as f:
            origin = f["origin"]
            traces = [f[r["digest"]] for r in rows]
    run.extra.update(origin=origin, experiment=mode, parent=idx)
    baseline = next(tr for r, tr in zip(rows, traces) if r["method"] == "A")
    for name, tr in zip(rows, traces):
        run.start(name["method"], len(rows))
        events = []
        n = min(len(tr), len(baseline))
        diff = np.flatnonzero(np.max(np.abs(tr[:n, 4:8]-baseline[:n, 4:8]), axis=1) > 1e-9)
        if len(diff):
            events.append([int(diff[0]), "指令首次偏离 A"])
        digest = sha256(tr.tobytes()).hexdigest()
        if name.get("digest", digest) != digest or accepted(tr) != (name["reason"] == "ok"):
            raise ValueError("轨迹校验或独立验收不一致")
        if "fork" in name:
            fork = name["fork"]
            if name["sample"]+20 > fork or not np.array_equal(tr[:fork], traces[0][:fork]):
                raise ValueError("共同前缀或相机时序错误")
            run.extra["prefix_sha256"] = sha256(tr[:fork].tobytes()).hexdigest()
            events.extend([[name["sample"], "拍摄"], [name["sample"]+20, "图像到达"], [fork, "分支"]])
        if name["release"] is not None:
            events.append([name["release"], "释放"])
        # The V2 writer stores post-step q and pre-integration wrench.
        # Align forces with pre-step geometry, retaining unmodified rows in raw.
        pose = np.vstack((origin+[0, 0, 34, 0], tr[:-1, :4]))
        seed = name.get("seed", (72000 if mode == "配对" else 73000)+idx)
        obs, sample = p0_readings(tr, seed, name.get("stress", True))
        if "fork" in name and len(tr) > fork and abs(name["fz"]-obs[fork, 2]) > 1e-10:
            raise ValueError("分支时观测重建失败")
        ch = wrench_channels(tr[:, 8:14], obs)
        ch.update(sample_ms=sample, arrival_ms=sample+1, section_mm=margin(pose[:, [0, 1, 3]]))
        ch.update(zip(("x_mm", "y_mm", "z_mm"), pose[:, :3].T))
        ch.update(zip(("cmd_x_mm", "cmd_y_mm", "cmd_z_mm"), tr[:, 4:7].T))
        ch.update(yaw_deg=np.degrees(pose[:, 3]), cmd_yaw_deg=np.degrees(tr[:, 7]),
                  released=tr[:, 14], post_z_mm=tr[:, 2])
        loaded = ch["norm_N"] > .2
        edges = np.flatnonzero(np.diff(np.r_[False, loaded, False])).reshape(-1, 2)
        ch["above_0.2N"] = loaded.astype(float)
        if len(edges):
            events.append([int(edges[0, 0]), "首次超过 0.2 N"])
        metrics = dict(name, digest=digest, peak_n=name["peak"], impulse_ns=float(ch["norm_N"].sum()*.001),
                       longest_contact_ms=max((int(b-a) for a, b in edges), default=0),
                       loaded_at_fork=bool(loaded[fork-1]) if "fork" in name else None,
                       first_delta_ms=int(diff[0]) if len(diff) else None, tolerance_1um=bool(accepted(tr, .001)))
        run.record(name["method"], metrics, np.arange(len(tr))*.001, ch, raw=tr,
                   model=dict(kind="v2"), qpos=pose/[1000, 1000, 1000, 1], events=events)


PROTOCOLS["p0"] = p0
