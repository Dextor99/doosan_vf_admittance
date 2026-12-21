import unittest

import mujoco as mj
import numpy as np

from contact_sim.fixture import ChamferBore
from contact_sim.frames import insertion_frame
from contact_sim.wrench import Wrench, resultant, peg_loads


class WrenchTests(unittest.TestCase):
    def test_known_arm(self):
        load = Wrench([0, 2, 0], [0, 0, 0])
        p = [.01, 0, 0]
        total = resultant([(p, load)], [0]*3)
        np.testing.assert_allclose(total.moment, [0, 0, .02])
        np.testing.assert_allclose(total.shift([0]*3, p).moment, 0, atol=1e-15)

    def test_pure_couple(self):
        loads = [([i*.01, 0, 0], Wrench([0, 2*i, 0], [0]*3)) for i in (-1, 1)]
        for ref in ([0]*3, [.1, -.03, .02]):
            total = resultant(loads, ref)
            np.testing.assert_array_equal(total.force, 0)
            np.testing.assert_allclose(total.moment, [0, 0, .04], atol=1e-15)

    def test_intrinsic_torque_and_rotation(self):
        load = Wrench([1, 2, 3], [4, 5, 6])
        task = resultant([([0]*3, load)], [0]*3).task(insertion_frame())
        np.testing.assert_allclose(task.force, [1, -2, -3])
        np.testing.assert_allclose(task.moment, [4, -5, -6])

    def test_invalid_vectors(self):
        for v in ([0, 1], [0, np.nan, 0], [0, 0, 0, 0]):
            with self.assertRaises(ValueError):
                Wrench(v, [0]*3)

    def test_separation_and_mirror(self):
        s = ChamferBore()
        m = mj.MjModel.from_xml_string(s.xml())
        d = mj.MjData(m)
        for axis in (0, 1):
            for sign in (-1, 1):
                for depth in (-.001, .00095):
                    mj.mj_resetData(m, d)
                    d.qpos[axis] = sign*.0006
                    d.qpos[2] = s.center_z(depth)
                    mj.mj_forward(m, d)
                    points, wrist, tip, a, b = peg_loads(m, d)
                    self.assertEqual(bool(points), depth > 0)
                    np.testing.assert_allclose(a.force, d.qfrc_constraint, atol=1e-12)
                    np.testing.assert_allclose(wrist-tip, [0, 0, .024])
                    direct = resultant([(p.position, p.load) for p in points], tip)
                    np.testing.assert_allclose(b.moment, direct.moment, atol=1e-15)
                    if depth > 0:
                        self.assertLess(sign*a.force[axis], 0)
                        self.assertGreater(a.force[2], 0)
                    else:
                        np.testing.assert_array_equal(a.moment, 0)
                        np.testing.assert_array_equal(b.force, 0)

    def test_both_geometry_orders_and_intrinsic_moment(self):
        from types import SimpleNamespace
        from unittest.mock import patch
        from contact_sim.wrench import peg_contacts

        geoms = {0: "wall_0", 1: "peg", 2: "other"}
        model = SimpleNamespace(geom=lambda k: SimpleNamespace(id=1) if k == "peg"
                                else SimpleNamespace(name=geoms[k]))
        axes = np.array([[0., 1, 0], [0, 0, 1], [1, 0, 0]])
        data = SimpleNamespace(contact=[SimpleNamespace(geom=pair, frame=axes, pos=np.zeros(3))
                                        for pair in [(0,1), (1,0), (2,1)]])
        def mock_force(m, d, index, raw):
            raw[:] = np.array([1, 2, 3, 4, 5, 6]) * (1 if index == 0 else -1)

        with patch("contact_sim.wrench.mj.mj_contactForce", side_effect=mock_force):
            contacts = list(peg_contacts(model, data))
        self.assertEqual(len(contacts), 2)
        for c in contacts:
            np.testing.assert_array_equal(c.load.force, [3, 1, 2])
            np.testing.assert_array_equal(c.load.moment, [6, 4, 5])

    def test_dynamic_four_directions_and_export(self):
        import csv
        import json
        from pathlib import Path
        from tempfile import TemporaryDirectory
        from unittest.mock import patch
        from experiments import records, wrench

        with TemporaryDirectory(dir=records.ROOT) as tmp, patch.object(records, "OUTPUTS", Path(tmp)):
            out = wrench.run()
            report = json.loads((out / "summary.json").read_text())
            self.assertTrue(report["direction_passed"])
            self.assertEqual(report["cases"]["center"]["points"], 0)
            with (out/"wrench_points.csv").open() as stream:
                self.assertEqual(sum(1 for _ in csv.DictReader(stream)),
                                 sum(s["points"] for s in report["cases"].values()))
            for comparison in report["mirror"].values():
                self.assertGreater(comparison["paired_contacts"], 0)
                self.assertLess(comparison["peak_lateral_sum_n"], 1e-7)
                self.assertLess(comparison["peak_axial_difference_n"], 1e-7)
