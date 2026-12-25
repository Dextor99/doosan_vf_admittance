"""Integration checks for fault handling during simulated seating."""
import csv
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from experiments import v70_d05_recovery as demo
from experiments.v70_d04_review import SOURCE


@unittest.skipUnless(SOURCE.is_dir(), 'historical D04 development traces unavailable')
class SeatingIntegration(unittest.TestCase):
    def test_fault_during_seating_blocks_release_until_safe(self):
        cfg = json.loads((demo.ROOT / 'configs/peg_factorial.json').read_text())
        model = demo.fit_frozen()
        with tempfile.TemporaryDirectory() as tmp, patch.object(demo, 'OUT', Path(tmp)):
            resumed = demo.run_case('vision', (2450, 2580), None, model, cfg)
            stopped = demo.run_case('wrench', None, (2450, 2800), model, cfg)
            self.assertEqual(resumed['reason'], 'ok')
            self.assertEqual(stopped['reason'], 'wrench_unavailable')
            self.assertIsNone(stopped['release_start_ms'])
            with open(Path(tmp)/'vision_decisions.csv', newline='') as stream:
                rows = list(csv.DictReader(stream))
            loss = next(r for r in rows if r['reason'] == 'vision_loss')
            restored = next(r for r in rows if r['reason'] == 'vision_restored')
            released = next(r for r in rows if r['release_ready'] == 'True')
            self.assertEqual(loss['seating_since_ms'], '')
            self.assertEqual(restored['seating_since_ms'], restored['time_ms'])
            self.assertGreaterEqual(int(released['time_ms']) - int(restored['time_ms']), 150)
            self.assertLess(int(released['tracking_sample_ms']), int(released['time_ms']))
            self.assertLessEqual(float(released['observed_z_mm']), -9.8)


if __name__ == '__main__':
    unittest.main()
