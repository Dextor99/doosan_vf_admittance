import unittest
import numpy as np

from assembly_lab import v7_contact as base
from assembly_lab.v7_height import disturbance
from Gemini.sprint1.src.compliant_sim import AdmittanceXY, CompliantSimulation
from Gemini.sprint1.src.run_a1 import grid, setup


class ServoTests(unittest.TestCase):
    def setUp(self):
        self.sim = CompliantSimulation(setup(next(grid()))[0], 3)
        self.noise = disturbance(37)

    def test_axes_angular_gain_and_fixed_translational_damping(self):
        old = self.sim.drives[3]
        self.sim.engage(.3, self.noise, kz=2., kr=8.)
        drive = self.sim.drives[3]
        q = self.sim.data.qpos.copy()
        q[:3] -= .001
        f, _ = drive.command(0, q, np.zeros(6))
        np.testing.assert_allclose(f, [.3, .3, 2.])
        self.assertEqual(drive.kr, 8.)
        self.assertEqual(drive.d, old.d)
        self.assertEqual(old.kr, 12.)
        with self.assertRaises(ValueError):
            self.sim.engage(0., self.noise)

    def test_admittance_equation_si_and_decay(self):
        adm = AdmittanceXY()
        np.testing.assert_allclose(adm.update([1.8, -3.6]), [.0001, -.0002])
        adm.update([0., 0.])
        np.testing.assert_allclose(adm.velocity, np.array([.01, -.02])/1.8)
        spring = AdmittanceXY(1., 80., 2000.)
        np.testing.assert_allclose(spring.update([2., 0.]), [.0001, 0.])
        with self.assertRaises(ValueError):
            spring.update([1., np.nan])
        with self.assertRaises(ValueError):
            AdmittanceXY(damping=-1.)

    def test_no_future_noise_no_double_update_and_no_z_trim(self):
        sim = self.sim
        error = np.zeros_like(self.noise)
        error[1418:1421, :2] = [[1.8, -1.8], [99., 99.], [99., 99.]]
        sim.engage(4., error, admittance_xy=True)
        sim.advance(1419)
        self.assertFalse(sim.ticks)
        sim.advance()
        sim.solve()
        self.assertEqual(sim.ticks, [(1420, 1418)])
        np.testing.assert_allclose(sim.drives[3].trim, [.0001, -.0001, 0.])
        sim.advance(20)
        self.assertEqual(sim.ticks[-1], (1440, 1438))

    def test_no_leakage_only_arrived_time_z_and_force_are_read(self):
        # Instrument every online history read, including the legacy release gate.
        sim = self.sim
        sim.design.parts[3].friction = .18  # the fixed D12 gate coefficient
        sim.engage(4., self.noise, admittance_xy=True)

        class Observation:
            def __init__(self, row):
                self.row = row

            def __getitem__(self, key):
                if key not in (0, 4, 12, slice(10, 12), slice(10, 13)):
                    raise AssertionError(f"hidden pose or contact field {key}")
                return self.row[key]

        class Arrivals(list):
            def __getitem__(self, index):
                step = round(sim.data.time / sim.dt)
                if index < 0:
                    index += len(self)
                if not 0 <= index <= step - base.DELAY:
                    raise AssertionError(f"unavailable sample {index} at {step}")
                return Observation(super().__getitem__(index))

        sim.history = Arrivals(sim.history)
        stop = base.follow(sim, np.zeros(2), 0., 2, self.noise, align_flat=True, lateral=True)
        self.assertEqual(stop, "")
        self.assertTrue(sim.released)
        self.assertEqual(len(sim.ticks), 151)
        with self.assertRaises(AssertionError):
            _ = sim.history[-1]
        with self.assertRaises(AssertionError):
            _ = sim.history[0][-1]
