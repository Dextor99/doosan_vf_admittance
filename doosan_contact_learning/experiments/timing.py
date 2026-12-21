"""T19 intervention checks on one simulated contact decision. No policy or actuation."""
from copy import deepcopy
from itertools import islice

from contact_sim.sensors import CHANNELS, Sensors
from contact_sim.snapshot import Snapshot
from .records import record_run
from .sensitivity import save
from .sensors import CONFIG, TimingAudit, setup

STEP = 2120
ISOLATED = ("pending_value", "pending_delay", "pending_drop", "future_sample",
            "future_early", "duplicate", "same_step", "command")
CONTROLS = tuple("visible_" + name for name in CHANNELS)


def probe(obs):
    """Two arbitrary test candidates. Only the observation crosses this boundary."""
    if any(obs[name]["status"] != "ok" for name in CHANNELS):
        return None, None
    tip = obs["vision"]["frames"][-1]["value"]["tip_m"][0]
    wrist = obs["wrist"]["frames"]
    fx = sum(m["value"]["wrench"][0] for m in wrist) / len(wrist)
    error = obs["pose"]["frames"][-1]["value"]["error_m"][0]
    features = dict(tip_x_mm=1000*tip, mean_fx_mn=1000*fx, error_x_mm=1000*error)
    score = features["tip_x_mm"] + features["mean_fx_mn"]/10 + features["error_x_mm"]
    return features, "test_A" if score >= 0 else "test_B"


def _change(msg):
    field = {"vision": "tip_m", "wrist": "wrench", "pose": "error_m"}[msg["channel"]]
    msg["value"][field][0] = -.2 if field == "wrench" else -.01


def _inject(sensors, case, timing):
    """Intervene before the decision tick passes through the live queue."""
    pending = sensors.state["pending"]
    delivered = sensors.state["delivered"]
    if case in ("future_sample", "future_early", "same_step", "duplicate"):
        channels = {"same_step": ("wrist", "pose"), "duplicate": ("wrist",)}.get(case, CHANNELS)
        for name in channels:
            msg = deepcopy(delivered[name][-1])
            period = sensors.period[name]
            if case != "duplicate":
                msg["seq"] = STEP // period + int(case != "same_step")
                msg["sampled"] = msg["seq"] * period
            msg["received"] = (msg["sampled"] + sensors.delay[name]
                               if case == "future_sample" else STEP)
            _change(msg)
            pending.append(msg)
    elif case.startswith("pending_"):
        delayed = [m for m in pending if m["received"] > STEP]
        if not delayed or not all(m["sampled"] < STEP for m in delayed):
            raise RuntimeError("Expected in-flight measurements before the decision")
        for msg in delayed:
            if case == "pending_value":
                _change(msg)
            elif case == "pending_delay":
                msg["received"] += 80
            else:
                timing.drop(STEP, msg)
                pending.remove(msg)


def check(snapshot, reference):
    """Restore before each intervention and compare with the uninterrupted trace."""
    features, choice = probe(reference)
    if choice is None:
        raise RuntimeError("Expected a complete decision")
    results, audit = [], []
    for case in ("baseline", *ISOLATED, *CONTROLS):
        run = snapshot.restore()
        timing = TimingAudit(run.model.opt.timestep, case)
        sensors = Sensors(run, on_receive=timing.receive)
        _inject(sensors, case, timing)
        offset = (lambda step: [-.000125, 0., 0.]) if case == "command" else None
        row = next(run.samples(observe_solve=sensors, command_offset=offset))
        if row["step"] != STEP or not row["command_update"] or not row["contacts"]:
            raise RuntimeError("Expected a contact decision at the test tick")
        if case in CONTROLS:
            _change(sensors.state["delivered"][case.removeprefix("visible_")][-1])
        obs = sensors.observation()
        timing.decision(sensors, obs)
        audit.extend(timing.rows)
        inputs, selected = probe(obs)
        equal = (obs == reference, inputs == features, selected == choice)
        expected = case not in CONTROLS
        results.append(dict(case=case, decision_step=STEP, **(inputs or {}),
            choice=selected, observations_equal=equal[0], features_equal=equal[1],
            choice_equal=equal[2], expected_equal=expected,
            cmd_x_m=row["cmd_x_m"], filtered_fx_n=sensors.state["filtered"][0],
            passed=selected is not None and equal == (expected,)*3))
    return results, audit


def run():
    with record_run("timing", CONFIG) as rec:
        source, sensors = setup(rec.parameters)
        rows = source.samples(observe_solve=sensors)
        for _ in islice(rows, STEP):
            pass
        snapshot = Snapshot.capture(source, rec.path.name)
        snapshot.save(rec.path/"before_decision.npz")
        next(rows)
        results, audit = check(snapshot, sensors.observation())
        save(rec.path/"comparisons.csv", results)
        save(rec.path/"timing_audit.csv", audit)
        if not all(r["passed"] for r in results):
            raise RuntimeError("Unexpected timing result, see comparisons.csv")
        rec.summary.update(decision_step=STEP, time_s=STEP*sensors.dt,
            selector="T19 test only", reference_choice=results[0]["choice"],
            isolated_unchanged=len(ISOLATED), visible_controls_flipped=len(CONTROLS))
    return rec.path


if __name__ == "__main__":
    print(run())
