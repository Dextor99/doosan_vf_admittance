"""T21b offline coordinate audit. All world geometry except the peg frame is illustrative."""
from dataclasses import asdict
from math import pi

import numpy as np

from contact_sim.frames import insertion_frame
from contact_sim.wrench import Wrench
from tasks import local
from tasks.task import describe
from .records import record_run, _write_json
from .split import CONFIG
from .task_interfaces import debug_rows, example


def frames():
    return dict(peg=insertion_frame(),
                surface=local.surface_frame((.01, .02, .03), (1, 0, .2), (.2, 0, -1),
                                            nominal_inward=(0, 0, -1)),
                placement=local.slot_frame((.05, -.01, .02), (0, 0, -1), (0, 1, 0)))


def audit(row, frame):
    case = example(row)
    desc = describe(row["task_id"])
    menu = case["fixture_screen"]["checks"]
    actions = []
    for check in menu:
        action = check["action"]
        delta = action["delta"]
        scaled = local.normalize(desc, delta)
        world = local.to_world(frame, delta)
        recovered = local.restore(desc, scaled)
        inverse = local.to_local(frame, world)
        error = float(np.max(np.abs(np.array([recovered, inverse])-delta)))
        if error > 1e-12:
            raise ValueError("action round trip")
        actions.append(dict(**action, normalized=scaled, world=world.tolist(),
                            recovered=recovered, inverse=inverse.tolist(), error_m=error))
    return dict(task_id=row["task_id"], episode_id=row["episode_id"],
                sources=case["sources"], description=asdict(desc),
                origin_world_m=frame.point_to_world((0, 0, 0)).tolist(),
                axes_world=local.axes(frame).tolist(), action_pivot="center",
                actions=actions)


def probes():
    frame = insertion_frame()
    old, new = (.01, 0, 0), (0, 0, 0)
    moments = []
    for sign in (1, -1):
        wrist = Wrench((0, 2*sign, 0), (0, 0, 0))
        shifted = local.local_wrench(frame, wrist, old, new)
        np.testing.assert_allclose(shifted.moment, (0, 0, -.02*sign), atol=1e-14)
        moments.append(shifted.moment.tolist())
    normal = (0, 0, -1)
    def surface(tangent, inward=normal, previous=None):
        return local.surface_frame(new, tangent, inward, nominal_inward=normal, previous=previous)

    failures = {}
    for name, probe in [
            ("normal_flip", lambda: surface((1, 0, 0), (0, 0, 1))),
            ("zero_tangent", lambda: surface(new)),
            ("jump", lambda: surface((0, 1, 0), previous=surface((1, 0, 0)))),
            ("rotation", lambda: local.restore(describe("peg"), (0, 0, 0, 0, 0, 1)))]:
        try:
            probe()
        except ValueError as exc:
            failures[name] = str(exc)
        else:
            raise ValueError(f"missed {name}")
    return dict(old_world_m=old, new_world_m=new, force_y_n=[2, -2], local_moments_nm=moments,
                half_turn_rad=[local.yaw_error_rad(pi, 0, n) for n in (1, 2)],
                expected_rejections=failures)


def main():
    with record_run("local_actions", CONFIG) as run:
        mapping = frames()
        cases = [audit(row, mapping[row["task_id"]]) for row in debug_rows(run.parameters)]
        _write_json(run.path/"actions.json", cases)
        checks = probes()
        _write_json(run.path/"probes.json", checks)
        actions = [a for case in cases for a in case["actions"]]
        run.summary.update(debug_only=True, physical_executions=0, tasks=len(cases),
                           candidates=len(actions), max_error_m=max(a["error_m"] for a in actions),
                           expected_rejections=len(checks["expected_rejections"]))
    print(run.path)


if __name__ == "__main__":
    main()
