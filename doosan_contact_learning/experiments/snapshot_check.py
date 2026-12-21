"""T16 save and resume in the middle of a contact feedback interval."""
import mujoco as mj

from contact_sim.admittance import AdmittanceConfig, LateralAdmittance
from contact_sim.snapshot import Snapshot, TrackingRun
from .closed_loop import CONFIG, grid_for
from .records import record_run
from .sensitivity import approach_setup


def shallow_contact(source):
    """Pause with the original iterator alive, partway through a feedback period."""
    stride = round(source.cfg["control_dt_s"] / source.model.opt.timestep)
    rows = source.samples(contact_details=True)
    for row in rows:
        if (row["contacts"] and source.step % stride == stride // 3
                and row["offset_x_task_m"] and source.force_sum.any()):
            return rows, row, stride
    raise RuntimeError("Missing mid-cycle contact")


def run():
    with record_run("snapshot_check", CONFIG) as rec:
        cfg = rec.parameters
        motion, xml = approach_setup(cfg, grid_for(cfg)[0], "+x")
        model = mj.MjModel.from_xml_string(xml)
        control = LateralAdmittance(AdmittanceConfig(**cfg["controller"]))
        source = TrackingRun(model, motion, control)
        rows, row, stride = shallow_contact(source)
        path = rec.path / "contact.npz"
        Snapshot.capture(source, rec.path.name).save(path)
        restored = Snapshot.load(path).restore()
        rec.summary.update(next_step=source.step, time_s=source.data.time,
                           cycle_steps_elapsed=source.step % stride,
                           offset_x_m=row["offset_x_task_m"], contacts_previous=row["contacts"])
        count = 0
        for original, replay in zip(rows, restored.samples(contact_details=True), strict=True):
            if original != replay:
                keys = [k for k in original if original[k] != replay[k]]
                raise RuntimeError(f"Mismatch at step {original['step']}: {keys}")
            count += 1
        if not count or Snapshot.capture(source).integration != Snapshot.capture(restored).integration:
            raise RuntimeError("Missing replay or terminal state mismatch")
        rec.summary.update(identical_rows=count, terminal_integration_equal=True)
    return rec.path


if __name__ == "__main__":
    print(run())
