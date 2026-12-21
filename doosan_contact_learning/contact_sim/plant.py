"""Three translation axes with MuJoCo position servos. World coordinates, SI."""
import math

import mujoco
import numpy as np

from .frames import insertion_frame, measure_insertion
from .geometry import PEG_HALF_LENGTH_M, PEG_RADIUS


def free_model_xml(cfg):
    """No fixture, gravity, joint damping, noise or outer admittance loop."""
    joints = []
    servos = []
    for name, axis in zip("xyz", ("1 0 0", "0 1 0", "0 0 1")):
        joints.append(f'      <joint name="{name}" type="slide" axis="{axis}"/>')
        servos.append(f'    <position joint="{name}" kp="{cfg["kp_n_m"]}" kv="{cfg["kd_ns_m"]}"/>')
    joint_xml = "\n".join(joints)
    servo_xml = "\n".join(servos)
    return f"""<mujoco model="free_space_v1">
  <option timestep="{cfg['physics_dt_s']}" gravity="0 0 0" integrator="Euler" solver="Newton"/>
  <worldbody>
    <body name="peg">
{joint_xml}
      <geom name="peg" type="cylinder" size="{PEG_RADIUS} {PEG_HALF_LENGTH_M}" mass="{cfg['mass_kg']}"/>
    </body>
  </worldbody>
  <actuator>
{servo_xml}
  </actuator>
</mujoco>
"""


def tracking_samples(model, cfg, *, contact_details=False, observe_solve=None, admittance=None):
    """Yield the initial state, every physics step and the terminal state.

    The reference is continuous. Only the sampled position goes to the servo.
    Euler evaluates forces at the beginning of each integration interval.
    """
    from .snapshot import TrackingRun
    yield from TrackingRun(model, cfg, admittance).samples(
        contact_details=contact_details, observe_solve=observe_solve)


def _tracking_samples(run, *, contact_details=False, observe_solve=None, command_offset=None):
    if run.finished:
        return
    model, cfg, data, admittance = run.model, run.cfg, run.data, run.admittance
    dt = model.opt.timestep
    if dt != cfg["physics_dt_s"]:
        raise ValueError("Model timestep differs from configuration")
    stride = round(cfg["control_dt_s"] / dt)
    move_steps = round(cfg["move_duration_s"] / dt)
    steps = move_steps + round(cfg["hold_duration_s"] / dt)
    start = np.asarray(cfg["initial_center_world_m"], dtype=float)
    target = np.asarray(cfg["target_center_world_m"], dtype=float)
    delta = target - start

    if admittance is not None:
        if admittance.config.period_s != cfg["control_dt_s"]:
            raise ValueError("Admittance period must match command period")
        frame = insertion_frame()
        force_sum = run.force_sum
        mean_task = run.mean_task

    for i in range(run.step, steps + 1):
        t = i * dt
        r = min(i / move_steps, 1.0)
        ref = start + delta * (r*r*(3 - 2*r)) if i < move_steps else target
        ref_vel = delta * (6*r*(1 - r) / cfg["move_duration_s"])
        update = i < steps and i % stride == 0
        if update:
            data.ctrl[:] = ref
            if command_offset is not None:
                # World-frame displacement sampled only at servo command boundaries.
                data.ctrl[:] += command_offset(i)
            if admittance is not None and i:
                # Average the completed interval [t-period, t), including free steps.
                mean_task[:] = frame.vector_to_task(force_sum / stride)
                force_sum.fill(0)
                state = admittance.step(mean_task)
                data.ctrl[:] += frame.vector_to_world(state.offset_task_m)

        # Copy pre-integration state to pair it with this solve's forces.
        pos = data.qpos.copy()
        vel = data.qvel.copy()
        if not math.isclose(data.time, t, abs_tol=1e-12):
            raise RuntimeError(f"Unexpected simulation clock at step {i}")
        if i < steps:
            if run.forces_n is not None:
                data.qfrc_applied[:] = run.forces_n[i] if i < len(run.forces_n) else 0.
            mujoco.mj_step(model, data)
        else:
            mujoco.mj_forward(model, data)
        if (data.warning.number.any() or not np.isfinite(data.qpos).all()
                or not np.isfinite(data.qvel).all()):
            raise RuntimeError(f"MuJoCo warning or nonfinite state at step {i}")

        pose = measure_insertion(pos)
        error = data.ctrl - pos
        row = dict(step=i, time_s=t, phase="move" if i < move_steps else "hold",
                   command_update=int(update), depth_m=pose.depth_m, contacts=data.ncon,
                   constraint_norm_n=float(np.linalg.norm(data.qfrc_constraint)),
                   error_m=float(np.linalg.norm(error)), path_error_m=float(np.linalg.norm(ref - pos)))
        for j, axis in enumerate("xyz"):
            row[f"ref_{axis}_m"] = ref[j]
            row[f"cmd_{axis}_m"] = data.ctrl[j]
            row[f"{axis}_m"] = pos[j]
            row[f"ref_v{axis}_m_s"] = ref_vel[j]
            row[f"v{axis}_m_s"] = vel[j]
            row[f"error_{axis}_m"] = error[j]
            row[f"servo_{axis}_n"] = data.qfrc_actuator[j]
        if contact_details:
            row["penetration_m"] = max([0.] + [-float(c.dist) for c in data.contact])
            row["geom_pairs"] = " ".join(f"{a}/{b}" for a,b in data.contact.geom)
            for axis, force in zip("xyz", data.qfrc_constraint):
                row[f"constraint_{axis}_n"] = float(force)
        if admittance is not None:
            # T12 verified the force identity for this three-slide peg with only wall contacts.
            if i < steps:
                force_sum += data.qfrc_constraint
            state = admittance.state
            for j, axis in enumerate("xy"):
                row[f"feedback_{axis}_task_n"] = mean_task[j]
                row[f"offset_{axis}_task_m"] = state.offset_task_m[j]
                row[f"speed_{axis}_task_m_s"] = state.velocity_task_m_s[j]
                row[f"speed_limit_{axis}"] = int(state.speed_limited_xy[j])
                row[f"offset_limit_{axis}"] = int(state.offset_limited_xy[j])
        run.step = min(i + 1, steps)
        run.finished = i == steps
        if observe_solve is not None:
            # qpos has advanced. Contact, geom pose and constraint data belong to t.
            observe_solve(model, data, row)
        yield row


def bore_model_xml(cfg, fixture=None):
    """Add the fixed fixture geoms to the unchanged T06 servo plant."""
    from xml.etree import ElementTree as ET
    from .fixture import StraightBore

    root = ET.fromstring(free_model_xml(cfg))
    root.set("model", "coaxial_straight_bore")
    ring = ET.fromstring((fixture or StraightBore()).xml())
    if ring.find("asset") is not None:
        root.set("model", "chamfer_approach")
        root.insert(1, ring.find("asset"))
    root.insert(0, ring.find("compiler"))  # Wall Euler angles are in radians.
    root.find("worldbody")[:0] = ring.findall("worldbody/geom")
    return ET.tostring(root, encoding="unicode") + "\n"
