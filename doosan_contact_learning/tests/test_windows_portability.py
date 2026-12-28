from copy import deepcopy
import json
from math import nextafter
import unittest

from experiments.calibrate import archive_groups
from experiments.split import CONFIG, digest, partition
from tools.windows_final import reference


class ArchiveTests(unittest.TestCase):
    def setUp(self):
        self.saved = json.loads(CONFIG.read_bytes())
        initial = [.00025, -.0003, .01]
        self.saved["episodes"] = [dict(
            episode_id="A", source_kind="simulation", task_id="peg",
            parent_id="A", part_id="part", fixture_family="ring", seed=42,
            initial=initial, initial_family=digest(initial), target=[.0002, .0004, .02])]

    def test_recover_coordinates_and_exact_assignment(self):
        plan = deepcopy(self.saved)
        row = plan["episodes"][0]
        row["initial"][0] = nextafter(row["initial"][0], 0)
        row["initial_family"] = digest(row["initial"])
        self.assertEqual(archive_groups(plan, self.saved), partition(self.saved)[0])
        self.assertEqual(plan, self.saved)

    def test_reject_other_changes(self):
        for key, value in (("initial_family", "changed"), ("seed", 43),
                           ("target", [.0002, .0004, nextafter(.02, 0)]),
                           ("target", [.00021, .0004, .02])):
            with self.subTest(key=key, value=value):
                plan = deepcopy(self.saved)
                plan["episodes"][0][key] = value
                with self.assertRaises(ValueError):
                    archive_groups(plan, self.saved)

    def test_held_out_reference(self):
        rows, routes = reference()
        self.assertEqual((len(rows), len(routes)), (960, 192))
