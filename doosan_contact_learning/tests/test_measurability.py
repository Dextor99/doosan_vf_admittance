import json
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch

from experiments import measurability as m


class MeasurementTests(unittest.TestCase):
    def test_static_levels(self):
        rows = [dict.fromkeys(("fx_n","fy_n","fz_n","mx_nm","my_nm","mz_nm"),0.)
                for _ in range(3)]
        for r,x in zip(rows,[.1,.10000001,.11]):
            r.update(group="baseline",fx_n=x)
        stats = m.static(rows)
        self.assertEqual(stats[0]["levels"],2)
        self.assertAlmostEqual(stats[0]["min_gap"],.01)
        self.assertIsNone(stats[3]["min_gap"])

    def test_clock(self):
        log = [dict(time_s=.02*i,mode="free-6d",target_x_mm=3,target_y_mm=4,target_z_mm=0,
                    actual_x_mm=0,actual_y_mm=0,actual_z_mm=0) for i in range(6)]
        self.assertIsNone(m.tracking(log)["repeated_sequence"])
        for i,r in enumerate(log):
            r["robot_sequence"]=str(i//5)
        got = m.tracking(log)
        self.assertEqual(got["repeated_sequence"],4)
        self.assertAlmostEqual(got["median_update_s"],.1)
        self.assertAlmostEqual(got["last_error_m"],.005)
        with self.assertRaises(ValueError):
            m.tracking(log[::-1])

    def test_pairing(self):
        data = [dict(episode_id=str(i),trial=t,action=a,x=i*t if a=="a" else 0)
                for t in (1,2) for i in (1,3) for a in ("a","b")]
        def evaluate(records):
            return m.summarize(records,"a","b",{"x":lambda r:r["x"]},[1,2])[0]
        self.assertEqual(evaluate(data)["median"],3.)
        self.assertEqual(evaluate(data)["parents"],2)
        for broken in (data[:-1],data*2):
            with self.assertRaises(ValueError):
                evaluate(broken)

    def test_unknown_is_not_zero(self):
        records = list(m.evidence([]))
        self.assertEqual(len({(r["task"],r["stage"],r["channel"]) for r in records}),64)
        self.assertTrue(all(r["status"]=="未知" and r["false_positive_rate"] is None
                            and r["false_negative_rate"] is None for r in records))

    def test_synthetic_and_missing(self):
        self.assertEqual(m.classify("results/sdu_step_hardware_20261112.csv"),"offline_excluded")
        with self.assertRaises(ValueError):
            m.classify("logs/new_contact.csv")
        with TemporaryDirectory() as tmp, patch.object(m,"LEGACY",Path(tmp)):
            cfg = json.loads(m.CONFIG.read_bytes())
            status = m.history(cfg,Path(tmp))
            self.assertEqual(status["verified"],0)
            self.assertIsNone(status["static_frames"])
            f = Path(tmp)/"results"/"offset_baseline_20261112.csv"
            f.parent.mkdir()
            f.write_text("different")
            with self.assertRaises(ValueError):
                m.history(cfg,Path(tmp))
