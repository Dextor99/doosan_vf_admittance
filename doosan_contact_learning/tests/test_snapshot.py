from dataclasses import replace
from itertools import islice
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

import mujoco as mj
import numpy as np

from contact_sim.admittance import AdmittanceConfig, LateralAdmittance
from contact_sim.snapshot import Snapshot, TrackingRun
from experiments.closed_loop import CONFIG, grid_for
from experiments.sensitivity import approach_setup


class SnapshotTests(unittest.TestCase):
    def setUp(self):
        cfg = json.loads(CONFIG.read_text())
        motion, xml = approach_setup(cfg, grid_for(cfg)[0], "+y")
        model = mj.MjModel.from_xml_string(xml)
        ctrl = LateralAdmittance(AdmittanceConfig(**cfg["controller"]))
        self.run_state = TrackingRun(model, motion, ctrl)

    def test_disk_mid_contact_and_control_boundary(self):
        source = self.run_state
        rows = source.samples(contact_details=True)
        for stop in (2133, 2160):
            list(islice(rows, stop - source.step))
            self.assertTrue(source.force_sum.any())
            self.assertTrue(source.admittance.state.offset_task_m[1])
            with TemporaryDirectory(dir=CONFIG.parent.parent) as folder:
                path = Path(folder) / "test.npz"
                Snapshot.capture(source).save(path)
                branch = Snapshot.load(path).restore()
            self.assertEqual(branch.step, stop)
            self.assertEqual(branch.admittance.state, source.admittance.state)
            self.assertEqual(list(islice(rows, 20)),
                             list(islice(branch.samples(contact_details=True), 20)))

    def test_external_force_clock_rng_and_isolation(self):
        source = self.run_state
        forces = np.zeros((6, 3))
        forces[3:6, 0] = [.01, -.02, .03]
        source = TrackingRun(source.model, source.cfg, forces_n=forces)
        source.records["pending"].append([5, .002])
        source.rng.random(3)
        source.model.geom_friction[0, 0] = .456
        rows = source.samples()
        list(islice(rows, 4))
        snap = Snapshot.capture(source)
        other = snap.restore()
        other.model.geom_friction[0, 0] = .321
        other.records["pending"].clear()
        other.forces_n[:] = 0
        other.data.qpos[0] = .1
        other.cfg["initial_center_world_m"][0] = .2
        branch = snap.restore()
        self.assertEqual(branch.model.geom_friction[0, 0], .456)
        self.assertEqual(branch.records["pending"], [[5, .002]])
        self.assertEqual(branch.rng.random(), source.rng.random())
        self.assertEqual(branch.data.qfrc_applied[0], .01)
        resumed = branch.samples()
        for expected in (-.02, .03, 0):
            self.assertEqual(next(rows), next(resumed))
            self.assertEqual(branch.data.qfrc_applied[0], expected)

    def test_terminal_once(self):
        source = self.run_state
        source.cfg.update(move_duration_s=.02, hold_duration_s=0.)
        rows = source.samples()
        list(islice(rows, 40))
        branch = Snapshot.capture(source).restore()
        self.assertEqual(list(rows), list(branch.samples()))
        self.assertEqual(list(Snapshot.capture(source).restore().samples()), [])

    def test_mismatches_rejected(self):
        snap = Snapshot.capture(self.run_state)
        for bad in (replace(snap, model=b""), replace(snap, integration=b""),
                    replace(snap, metadata=json.dumps(dict(json.loads(snap.metadata), step=1))),
                    replace(snap, metadata=json.dumps(dict(json.loads(snap.metadata), mujoco="0")))):
            with self.assertRaises(ValueError):
                bad.restore()
