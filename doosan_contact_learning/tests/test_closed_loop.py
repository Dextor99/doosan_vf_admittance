import json
import unittest

import mujoco as mj
import numpy as np

from contact_sim.admittance import AdmittanceConfig, LateralAdmittance
from contact_sim.plant import tracking_samples
from experiments.closed_loop import CONFIG, grid_for
from experiments.sensitivity import approach_setup, metrics


class ClosedLoopTests(unittest.TestCase):
    def setUp(self):
        self.cfg = json.loads(CONFIG.read_text())
        self.control = LateralAdmittance(AdmittanceConfig(**self.cfg["controller"]))

    def test_period_mismatch(self):
        self.cfg["controller"]["period_s"] = .01
        with self.assertRaises(ValueError):
            grid_for(self.cfg)

    def test_feedback_delay_task_y_sign_and_reference(self):
        factors = grid_for(self.cfg)[0]
        motion, xml = approach_setup(self.cfg, factors, "+y")
        m = mj.MjModel.from_xml_string(xml)
        off = list(tracking_samples(m, motion, contact_details=True))
        self.control.step((.1, .1, .1))
        on = list(tracking_samples(m, motion, contact_details=True, admittance=self.control))
        stride = round(motion["control_dt_s"] / factors[0])
        self.assertEqual(on[0]["cmd_x_m"], 0)
        first = next(i for i, row in enumerate(on) if row["contacts"])
        change = next(i for i, row in enumerate(on) if row["cmd_y_m"] != off[i]["cmd_y_m"])
        self.assertEqual(change, (first//stride + 1)*stride)
        self.assertGreater(on[change]["feedback_y_task_n"], 0)
        self.assertLess(on[change]["cmd_y_m"], off[change]["cmd_y_m"])
        for i, (a, b) in enumerate(zip(off, on, strict=True)):
            self.assertEqual(a["cmd_z_m"], b["cmd_z_m"])
            if i and b["command_update"]:
                mean = np.mean([r["constraint_y_n"] for r in on[i-stride:i]])
                self.assertAlmostEqual(b["feedback_y_task_n"], -mean, delta=1e-13)
            elif i:
                self.assertEqual(b["cmd_y_m"], on[i-1]["cmd_y_m"])
        base = metrics(off, "+y", factors[0])
        result = metrics(on, "+y", factors[0])
        self.assertLess(result["lateral_abs_impulse_ns"], base["lateral_abs_impulse_ns"])
        self.assertGreater(result["final_depth_m"], base["final_depth_m"])
