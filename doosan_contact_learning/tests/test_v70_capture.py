import unittest
from collections import Counter
import numpy as np
from experiments.v70_capture import targets, pair
from experiments.v70_capture_audit import verify


class CaptureTests(unittest.TestCase):
    def test_exact_cohorts(self):
        cases = targets()
        self.assertEqual(Counter(r["group"] for r in cases),{"ok":5,"rim":23,"timeout":18})
        self.assertEqual(len({r["key"] for r in cases}),46)
        self.assertEqual(Counter(r["gap"] for r in cases if r["group"]=="timeout"),{3:14,4:2,5:2})

    def test_common_prefix_and_dual_result(self):
        a,b = pair((targets()[-1],1,.18,3))
        self.assertEqual(a["prefix"],b["prefix"])
        self.assertEqual(a["result"],"rim")
        self.assertTrue(a["seated"])
        self.assertFalse(a["precise"])
        row = {key:str(v) for key,v in a.items()}
        verify(row)
        with self.assertRaises(ValueError):
            verify(dict(row,precise="True"))
