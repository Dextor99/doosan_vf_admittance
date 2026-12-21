import unittest

import mujoco

from contact_sim.geometry import contacts, model_xml


class GeometryTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.model = mujoco.MjModel.from_xml_string(model_xml())

    def test_centered_path(self):
        self.assertEqual(self.model.nq, 3)
        for mm in range(-20, 21):
            self.assertEqual(contacts(self.model, 0, 0, mm / 1000), 0)

    def test_radial_clearance(self):
        for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            with self.subTest(direction=(dx, dy)):
                self.assertEqual(contacts(self.model, dx*0.0004, dy*0.0004, 0), 0)
                self.assertGreater(contacts(self.model, dx*0.0006, dy*0.0006, 0), 0)

    def test_offset_above_hole(self):
        self.assertEqual(contacts(self.model, 0.0006, 0, 0.02), 0)
