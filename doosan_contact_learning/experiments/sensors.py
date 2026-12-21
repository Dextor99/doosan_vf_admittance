"""T18/T19 record delayed task-frame observations and audit their use."""
import argparse
import json
from pathlib import Path

import mujoco as mj

from contact_sim.admittance import AdmittanceConfig, LateralAdmittance
from contact_sim.sensors import CHANNELS, Sensors
from contact_sim.snapshot import Snapshot, TrackingRun
from .closed_loop import grid_for
from .records import ROOT, record_run
from .sensitivity import approach_setup, save

CONFIG = ROOT/"configs"/"sensors.json"


def setup(cfg, *, on_receive=None):
    plant = cfg["plant"]
    motion, xml = approach_setup(plant, grid_for(plant)[0], "+x")
    ctrl = LateralAdmittance(AdmittanceConfig(**plant["controller"]))
    source = TrackingRun(mj.MjModel.from_xml_string(xml), motion, ctrl)
    return source, Sensors(source, cfg["sensors"], on_receive=on_receive)


class TimingAudit:
    """Offline metadata only. Keep the log out of observations and snapshots."""

    def __init__(self, dt, case="default"):
        self.dt = dt
        self.case = case
        self.rows = []

    def _log(self, event, step, name, msg, status, reason=None):
        used = event == "decision" and reason is None
        sampled = msg.get("sampled")
        self.rows.append(dict(case=self.case, event=event, step=step,
            decision_step=step if event == "decision" else None, time_s=step*self.dt,
            channel=name, status=status, seq=msg.get("seq"), clock=msg.get("clock"),
            valid=msg.get("valid"), sampled=sampled, received=msg.get("received"),
            age_s=(step-sampled)*self.dt if type(sampled) is int and sampled <= step else None,
            used_step=step if used else None, reason=reason))

    def receive(self, step, msg, reason):
        self._log("receive", step, msg["channel"], msg,
                  "rejected" if reason else "accepted", reason)

    def drop(self, step, msg):
        self._log("drop", step, msg["channel"], msg, "dropped", "simulated_loss")

    def decision(self, sensors, obs):
        step = obs["step"]
        for name in CHANNELS:
            stream = obs[name]
            status = stream["status"]
            if stream["frames"]:
                for msg in stream["frames"]:
                    self._log("decision", step, name, msg, status)
            else:
                buf = sensors.state["delivered"][name]
                last = buf[-1] if buf else sensors.state["invalid"].get(name, {})
                self._log("decision", step, name, last, status, status)
        for msg in sensors.state["pending"]:
            name = msg["channel"]
            self._log("decision", step, name, msg, obs[name]["status"], "not_received")


def run(config=CONFIG):
    with record_run("sensors", Path(config)) as rec:
        timing = TimingAudit(rec.parameters["plant"]["motion"]["physics_dt_s"])
        source, sensors = setup(rec.parameters, on_receive=timing.receive)
        samples = []
        checkpoint = rec.path/"contact.npz"
        for row in source.samples(observe_solve=sensors):
            if row["command_update"]:
                obs = sensors.observation()
                samples.append(obs)
                timing.decision(sensors, obs)
            if row["contacts"] and source.force_sum.any() and not checkpoint.exists():
                Snapshot.capture(source, rec.path.name).save(checkpoint)
                cut = source.step
        if not checkpoint.exists():
            raise RuntimeError("No contact checkpoint")
        branch = Snapshot.load(checkpoint).restore()
        resumed = Sensors(branch)
        replay = [resumed.observation() for r in branch.samples(observe_solve=resumed)
                  if r["command_update"]]
        if not replay or replay != [s for s in samples if s["step"] >= cut]:
            raise RuntimeError("Restored observations differ")
        with (rec.path/"observations.jsonl").open("w") as stream:
            for obs in samples:
                stream.write(json.dumps(obs, allow_nan=False)+"\n")
        save(rec.path/"timing_audit.csv", timing.rows)
        rec.summary.update(physics_dt_s=sensors.dt, decisions=len(samples),
            all_ready=sum(all(o[n]["status"] == "ok" for n in CHANNELS) for o in samples),
            expired_vision_s=[o["time_s"] for o in samples if o["vision"]["status"]=="expired"],
            history=sensors.history, snapshot_step=cut, identical_after_restore=len(replay))
        from .sensors_plot import draw
        draw(rec.path, samples)
    return rec.path


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=CONFIG)
    print(run(parser.parse_args().config))
