import json
import os
from pathlib import Path
import subprocess
import sys
import unittest


class ContactCheck(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.data = json.loads(subprocess.check_output(
            [sys.executable, '-m', 'experiments.d_contact_check'],
            env=dict(os.environ, D_FIXTURE_VERSION='2')))
        cls.rows = cls.data['cases']

    def test_post(self):
        for row in self.rows[:2]:
            self.assertIsNone(row['first_contact_z_mm'])
            self.assertIn('hold',row['feasible'])
        for row in self.rows[2:4]:
            self.assertEqual(row['first_contact_z_mm'],29)
            self.assertEqual(row['x_mm']*row['fx_per_fz'],-4)
            self.assertEqual(row['mz_per_fz_mm'],0)
            self.assertEqual(row['feasible'],['x+' if row['x_mm']<0 else 'x-'])

    def test_yaw(self):
        for i in (4,6):
            a,b = self.rows[i:i+2]
            self.assertAlmostEqual(a['first_contact_z_mm'],b['first_contact_z_mm'])
            self.assertTrue(19<a['first_contact_z_mm']<20)
            self.assertEqual(a['fx_per_fz'],b['fx_per_fz'])
            self.assertAlmostEqual(a['mz_per_fz_mm'],-b['mz_per_fz_mm'])
            self.assertGreater(a['mz_per_fz_mm'],39)
            self.assertEqual((a['feasible'],b['feasible']),(['yaw+'],['yaw-']))

    def test_continuous(self):
        self.assertTrue(5.1<self.data['translation_limit_deg']<5.3)
        for key,expected in [('5',0.111091234),('5.4',-0.109157712)]:
            self.assertAlmostEqual(self.data['yaw_pairs'][key]['best_margin_mm'],expected)
        path = Path(__file__).resolve().parents[1]/'docs/V60/work/fixture_v2/contact.json'
        saved = json.loads(path.read_text())
        for row, ref in zip(self.rows,saved['cases'],strict=True):
            self.assertEqual(row['feasible'],ref['feasible'])
