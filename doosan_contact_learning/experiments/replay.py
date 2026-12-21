"""T17 compare uninterrupted trajectories to ABA and BAB snapshot branches."""
from itertools import islice, zip_longest
import math

import mujoco as mj
import numpy as np

from contact_sim.admittance import AdmittanceConfig, LateralAdmittance
from contact_sim.fixture import ChamferBore
from contact_sim.snapshot import SPEC, Snapshot, TrackingRun
from .closed_loop import CONFIG, grid_for
from .records import record_run
from .snapshot_check import shallow_contact
from .sensitivity import approach_setup, save


def correction(action, first, stride, amount, direction=(-1., 0.)):
    """Hold the resulting lateral target after five equal command increments."""
    if action not in ("A", "B"):
        raise ValueError("Unknown replay action")

    def offset(step):
        fraction = min(5, max(0, 1 + (step-first)//stride)) / 5
        scale = amount * fraction if action == "B" else 0.
        return (scale*direction[0], scale*direction[1], 0.)
    return offset


def trace(run, rows, action):
    samples = []
    states = []
    for row in rows:
        # The output row refers to t, integration state to the end of this step.
        state = np.empty(mj.mj_stateSize(run.model, SPEC))
        mj.mj_getState(run.model, run.data, state, SPEC)
        states.append(state)
        samples.append(dict(action=action, exit_reason="finished" if run.finished else "", **row))
    return samples, np.array(states)


def compare(name, reference, candidate):
    original, x = reference
    replay, y = candidate
    n = min(len(x), len(y))
    diff = dict(branch=name, rows=len(replay), exit_reason=replay[-1]["exit_reason"] if replay else "empty",
                first_step="", first_time_s="", fields="",
                max_state_abs=float(np.max(np.abs(x[:n]-y[:n]))) if n else None,
                peak_delta_n=(max(r["constraint_norm_n"] for r in replay) -
                              max(r["constraint_norm_n"] for r in original)) if n else None)
    for i, (a, b) in enumerate(zip_longest(original, replay)):
        if a is None or b is None:
            fields = ["length"]
        else:
            fields = sorted(key for key in a.keys() | b.keys()
                            if key not in a or key not in b or a[key] != b[key])
            if not np.array_equal(x[i], y[i]):
                fields.append("integration_end")
        if fields:
            row = a or b
            diff.update(first_step=row["step"], first_time_s=row["time_s"], fields=" ".join(fields))
            break
    diff["equal"] = not diff["fields"] and diff["exit_reason"] == "finished"
    return diff


def outcomes(rows, dt):
    return dict(final_depth_mm=1000*rows[-1]["depth_m"],
                final_radius_mm=1000*math.hypot(rows[-1]["x_m"], rows[-1]["y_m"]),
                peak_n=max(r["constraint_norm_n"] for r in rows),
                lateral_impulse_mns=1000*dt*sum(math.hypot(r["constraint_x_n"], r["constraint_y_n"])
                                                 for r in rows[:-1]))


def run():
    with record_run("replay", CONFIG) as rec:
        cfg = rec.parameters
        factors = grid_for(cfg)[0]
        motion, xml = approach_setup(cfg, factors, "+x")
        dt = motion["physics_dt_s"]
        amount = .25*ChamferBore().clearance_m

        def fresh():
            return TrackingRun(mj.MjModel.from_xml_string(xml), motion,
                               LateralAdmittance(AdmittanceConfig(**cfg["controller"])))

        source = fresh()
        rows, _, stride = shallow_contact(source)
        cut = source.step
        first = ((cut+stride-1)//stride)*stride
        path = rec.path/"contact.npz"
        Snapshot.capture(source, rec.path.name).save(path)
        refs = {"A": trace(source, rows, "A")}

        def drive(branch, action):
            return branch.samples(contact_details=True,
                                  command_offset=correction(action, first, stride, amount))

        continuous = fresh()
        rows = drive(continuous, "B")
        for _ in islice(rows, cut):
            pass
        refs["B"] = trace(continuous, rows, "B")
        snap = Snapshot.load(path)
        diffs = []
        for order in ("ABA", "BAB"):
            for index, action in enumerate(order, 1):
                branch = snap.restore()
                result = trace(branch, drive(branch, action), action)
                diffs.append(compare(f"{order}_{index}_{action}", refs[action], result))
        save(rec.path/"replay_diff.csv", diffs)
        if not all(d["equal"] for d in diffs):
            raise RuntimeError("Replay mismatch, see replay_diff.csv")
        a, b = refs["A"][0], refs["B"][0]
        pairs = list(zip(a, b, strict=True))
        if any(u["cmd_z_m"] != v["cmd_z_m"] for u,v in pairs):
            raise RuntimeError("Axial commands differ")
        changes = {}
        for key in ("cmd_x_m", "x_m", "constraint_x_n", "depth_m"):
            change = next((u for u,v in pairs if u[key] != v[key]), None)
            if change is None:
                raise RuntimeError(f"No branch difference for {key}")
            changes[key] = dict(step=change["step"], time_s=change["time_s"])
        if changes["cmd_x_m"]["step"] != first or changes["x_m"]["step"] != first+1:
            raise RuntimeError("Unexpected command or response timing")
        rec.summary.update(snapshot_step=cut, first_command_step=first, correction_m=-amount,
                           increments=5, matched=len(diffs), rows=len(a), first_changes=changes)
        for action, (samples, _) in refs.items():
            save(rec.path/f"trace_{action}.csv", samples)
            rec.summary[action] = outcomes(samples, dt)
        from .replay_plot import draw
        draw(rec.path, a, b, first*dt)
    return rec.path


if __name__ == "__main__":
    print(run())
