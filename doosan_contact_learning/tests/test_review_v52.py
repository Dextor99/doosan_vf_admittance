import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch

from experiments import records, review_v52 as review


class ReviewTests(unittest.TestCase):
    def test_supplement(self):
        with TemporaryDirectory() as tmp, patch.object(records, "OUTPUTS", Path(tmp)):
            folder = review.run()
            table = review.rows(folder/"hardware_log_audit.csv")
            self.assertEqual(len(table), 14)
            notes = [r for r in table if r["stop_record"]]
            self.assertEqual(len(notes), 2)
            self.assertTrue(all(not r["timestamp"] and not r["row_id"] for r in notes))
            first = review.rows(folder/"first_per_sequence.csv")
            self.assertEqual([int(r["robot_sequence"]) for r in first], list(range(99,172)))
            self.assertEqual(first[-1]["row"], "360")
            cards = review.rows(folder/"measurement_cards.csv")
            self.assertEqual(len(cards), 64)
            self.assertTrue(all(r["status"]=="未知" and not r["mode_label"] for r in cards))

    def test_direction(self):
        r = dict(row=1,time_s=.1,host_actual_mm=1,host_actual_deg=0,robot_sequence=1)
        for a in "xyz":
            r.update({f"target_{a}_mm":1,f"controller_{a}_mm":2,f"actual_{a}_mm":0})
        result = next(review.differences([r]))
        self.assertEqual(result["target_minus_controller_x_mm"], -1)
        self.assertEqual(result["controller_minus_actual_x_mm"], 2)
